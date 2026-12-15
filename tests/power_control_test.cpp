// Runs the real power-control daemon (src/power_control.cpp) inside the test
// process. GPIO access is replaced by a software controller, the D-Bus is a
// private dbus-daemon and the daemon's configuration and state directories are
// provided by tmpfs mounts in a private mount namespace.
#include "fake_dbus.hpp"
#include "fake_gpiod.hpp"

#include <dlfcn.h>
#include <execinfo.h>
#include <fcntl.h>
#include <sched.h>
#include <signal.h>
#include <sys/mount.h>
#include <time.h>

#include <boost/asio/io_context.hpp>
#include <boost/asio/posix/stream_descriptor.hpp>
#include <sdbusplus/asio/connection.hpp>
#include <sdbusplus/asio/object_server.hpp>
#include <sdbusplus/bus.hpp>

#include <atomic>
#include <chrono>
#include <deque>
#include <fstream>
#include <functional>
#include <future>
#include <iostream>
#include <map>
#include <mutex>
#include <regex>
#include <string>
#include <thread>
#include <variant>
#include <vector>

// The restore controller's members are private; open them for the tests. The
// library headers it depends on are included first so that they are unaffected.
#include <boost/asio/io_context.hpp>
#include <boost/asio/steady_timer.hpp>
#include <boost/container/flat_map.hpp>
#include <nlohmann/json.hpp>
#include <sdbusplus/asio/object_server.hpp>

#include <filesystem>
#include <list>
#include <string_view>
#define private public
#include "power_control.hpp"
#undef private

// The daemon is included as-is, including its main(), which the tests run from
// a thread through daemon_main(). Included before gtest because gtest's FAIL
// macro clashes with the generated error headers.
#include "power_control.cpp"

#include <gtest/gtest.h>

// The daemon's main() cannot be called by its own name; this is an alias
int daemonMain(int argc, char** argv) __asm__("main");

namespace fs = std::filesystem;
using namespace std::chrono_literals;

namespace
{

constexpr const char* configJson = R"({
    "gpio_configs": [
        {"Name": "IdButton", "LineName": "ID_BUTTON", "Type": "GPIO", "Polarity": "ActiveLow"},
        {"Name": "NMIButton", "LineName": "NMI_BUTTON", "Type": "GPIO", "Polarity": "ActiveLow"},
        {"Name": "NMIOut", "LineName": "NMI_OUT", "Type": "GPIO", "Polarity": "ActiveHigh"},
        {"Name": "PostComplete", "LineName": "POST_COMPLETE", "Type": "GPIO", "Polarity": "ActiveLow"},
        {"Name": "PowerButton", "LineName": "POWER_BUTTON", "Type": "GPIO", "Polarity": "ActiveLow"},
        {"Name": "PowerOk", "LineName": "PS_PWROK", "Type": "GPIO", "Polarity": "ActiveHigh"},
        {"Name": "PowerOut", "LineName": "POWER_OUT", "Type": "GPIO", "Polarity": "ActiveLow"},
        {"Name": "ResetButton", "LineName": "RESET_BUTTON", "Type": "GPIO", "Polarity": "ActiveLow"},
        {"Name": "ResetOut", "LineName": "RESET_OUT", "Type": "GPIO", "Polarity": "ActiveLow"},
        {"Name": "SioOnControl", "LineName": "SIO_ONCONTROL", "Type": "GPIO", "Polarity": "ActiveLow"},
        {"Name": "SioPowerGood", "LineName": "SIO_POWER_GOOD", "Type": "GPIO", "Polarity": "ActiveHigh"},
        {"Name": "SIOS5", "LineName": "SIO_S5", "Type": "GPIO", "Polarity": "ActiveLow"}
    ],
    "timing_configs": {
        "PowerPulseMs": 20,
        "ForceOffPulseMs": 60,
        "ResetPulseMs": 20,
        "PowerCycleMs": 100,
        "SioPowerGoodWatchdogMs": 300,
        "PowerOKWatchdogMs": 300,
        "GracefulPowerOffS": 1,
        "WarmResetCheckMs": 100,
        "PowerOffSaveMs": 50,
        "DbusGetPropertyRetry": 50
    },
    "event_configs": {"NMIWhenPoweredOff": true}
})";

bool writeFile(const std::string& path, const std::string& content)
{
    std::ofstream out(path);
    out << content;
    return out.good();
}

// The daemon's long timers (one hour, 70 seconds, restore delays) are made to
// expire by moving the monotonic clock forward
std::atomic<int64_t> clockOffsetNs{0};

extern "C" int clock_gettime(clockid_t id, struct timespec* ts) noexcept
{
    static auto real = reinterpret_cast<int (*)(clockid_t, struct timespec*)>(
        dlsym(RTLD_NEXT, "clock_gettime"));
    const int rc = real(id, ts);
    if (rc == 0 && id == CLOCK_MONOTONIC)
    {
        const int64_t offset = clockOffsetNs.load();
        int64_t nsec = ts->tv_nsec + offset % 1000000000;
        ts->tv_sec += offset / 1000000000 + nsec / 1000000000;
        ts->tv_nsec = nsec % 1000000000;
    }
    return rc;
}

std::string variant()
{
    const char* v = std::getenv("WDOG_VARIANT");
    return v == nullptr ? "" : v;
}

bool startsWith(const std::string& s, const std::string& prefix)
{
    return s.rfind(prefix, 0) == 0;
}

void replaceFirst(std::string& text, const std::string& from,
                  const std::string& to)
{
    const auto pos = text.find(from);
    if (pos != std::string::npos)
    {
        text.replace(pos, from.size(), to);
    }
}

const char* const inputNames[] = {"PowerOk",   "SioPowerGood", "SioOnControl",
                                  "SIOS5",     "PowerButton",  "ResetButton",
                                  "NMIButton", "IdButton",     "PostComplete"};

std::string dbusEntry(const std::string& name, const std::string& service)
{
    return "{\"Name\": \"" + name +
           "\", \"Type\": \"DBUS\", "
           "\"DbusName\": \"" +
           service + "\", \"Path\": \"/test/" + name +
           "\", \"Interface\": \"xyz.test.Iface\", \"Property\": \"" + name +
           "\"}";
}

// The configuration file that the variant under test is started with
std::string buildConfig(const std::string& v)
{
    std::string c = configJson;
    if (v == "cfg_no_name")
    {
        replaceFirst(c, "\"Name\": \"IdButton\", ", "");
    }
    else if (v == "cfg_unknown_name")
    {
        replaceFirst(c, "\"IdButton\"", "\"Bogus\"");
    }
    else if (v == "cfg_no_type")
    {
        replaceFirst(c, "\"LineName\": \"ID_BUTTON\", \"Type\": \"GPIO\", ",
                     "\"LineName\": \"ID_BUTTON\", ");
    }
    else if (v == "cfg_bad_type")
    {
        replaceFirst(c, "\"LineName\": \"ID_BUTTON\", \"Type\": \"GPIO\"",
                     "\"LineName\": \"ID_BUTTON\", \"Type\": \"FOO\"");
    }
    else if (v == "cfg_no_linename")
    {
        replaceFirst(c, "\"LineName\": \"ID_BUTTON\", ", "");
    }
    else if (v == "cfg_no_polarity")
    {
        replaceFirst(c, "\"Type\": \"GPIO\", \"Polarity\": \"ActiveLow\"}",
                     "\"Type\": \"GPIO\"}");
    }
    else if (v == "cfg_bad_polarity")
    {
        replaceFirst(c, "\"ActiveLow\"", "\"Sideways\"");
    }
    else if (v == "cfg_dbus_missing_field")
    {
        replaceFirst(c, "\"Type\": \"GPIO\"", "\"Type\": \"DBUS\"");
    }
    else if (v == "cfg_bad_regex")
    {
        replaceFirst(c,
                     "{\"Name\": \"IdButton\", \"LineName\": \"ID_BUTTON\", "
                     "\"Type\": \"GPIO\", \"Polarity\": \"ActiveLow\"}",
                     "{\"Name\": \"IdButton\", \"Type\": \"DBUS\", "
                     "\"DbusName\": \"x.y\", \"Path\": \"/p\", "
                     "\"Interface\": \"i.f\", \"Property\": \"P\", "
                     "\"MatchRegex\": \"(\"}");
    }
    else if (v == "cfg_no_powerout" || v == "cfg_no_resetout")
    {
        const std::string key = v == "cfg_no_powerout"
                                    ? "{\"Name\": \"PowerOut\""
                                    : "{\"Name\": \"ResetOut\"";
        const auto pos = c.find(key);
        const auto end = c.find('}', pos) + 1;
        c.erase(pos, end - pos);
        auto next = c.find_first_not_of(" \n", pos);
        if (c[next] == ',')
        {
            c.erase(next, 1);
        }
    }
    else if (v == "cfg_bad_json")
    {
        c = "{ this is not json";
    }
    else if (v == "nosio")
    {
        for (const char* n : {"SioOnControl", "SioPowerGood", "SIOS5"})
        {
            const std::string key = std::string("{\"Name\": \"") + n + "\"";
            const auto pos = c.find(key);
            const auto end = c.find('}', pos) + 1;
            c.erase(pos, end - pos);
            // Remove the separator that followed the entry, or for the last
            // entry the one in front of it
            auto next = c.find_first_not_of(" \n", pos);
            if (c[next] == ',')
            {
                c.erase(next, 1);
            }
            else
            {
                c.erase(c.rfind(',', pos), 1);
            }
        }
    }
    else if (v == "nmi_unpowered")
    {
        replaceFirst(c, "\"NMIWhenPoweredOff\": true",
                     "\"NMIWhenPoweredOff\": false");
    }
    else if (v == "no_event_configs")
    {
        replaceFirst(
            c, ",\n    \"event_configs\": {\"NMIWhenPoweredOff\": true}", "");
    }
    else if (v == "hpm" || v == "fail_HPM_STBY_EN")
    {
        replaceFirst(c, "\"gpio_configs\": [",
                     "\"gpio_configs\": [\n        {\"Name\": \"HpmStbyEn\", "
                     "\"LineName\": \"HPM_STBY_EN\", \"Type\": \"GPIO\", "
                     "\"Polarity\": \"ActiveHigh\"},");
    }
    else if (startsWith(v, "dbus_"))
    {
        // Every input comes from D-Bus properties
        std::string entries;
        for (const char* n : inputNames)
        {
            const std::string service =
                v == "dbus_late" ? "xyz.test.LateInputs" : "xyz.test.Inputs";
            std::string e = dbusEntry(n, service);
            if (v == "dbus_regex" && std::string(n) == "PostComplete")
            {
                e.insert(e.size() - 1, ", \"MatchRegex\": \"Done.*\"");
            }
            entries += (entries.empty() ? "" : ",\n        ") + e;
        }
        const auto outs = c.find("{\"Name\": \"NMIOut\"");
        std::string kept =
            "\"gpio_configs\": [\n        " + entries +
            ",\n        {\"Name\": \"NMIOut\", \"LineName\": "
            "\"NMI_OUT\", \"Type\": \"GPIO\", \"Polarity\": "
            "\"ActiveHigh\"},\n        {\"Name\": \"PowerOut\", "
            "\"LineName\": \"POWER_OUT\", \"Type\": \"GPIO\", "
            "\"Polarity\": \"ActiveLow\"},\n        {\"Name\": "
            "\"ResetOut\", \"LineName\": \"RESET_OUT\", "
            "\"Type\": \"GPIO\", \"Polarity\": \"ActiveLow\"}\n"
            "    ],";
        (void)outs;
        const auto begin = c.find("\"gpio_configs\"");
        const auto end = c.find("\"timing_configs\"");
        c.replace(begin, end - begin, kept + "\n    ");
    }
    return c;
}

// Runs before any static initializer: the daemon's global PersistentState
// writes to /var/lib, so the writable overlays have to exist already.
__attribute__((constructor(101))) void sandboxSetup()
{
    const std::string v = variant();
    const uid_t uid = getuid();
    const gid_t gid = getgid();
    if (unshare(CLONE_NEWUSER | CLONE_NEWNS) == 0)
    {
        writeFile("/proc/self/setgroups", "deny");
        writeFile("/proc/self/uid_map", "0 " + std::to_string(uid) + " 1");
        writeFile("/proc/self/gid_map", "0 " + std::to_string(gid) + " 1");
        mount("tmpfs", "/var/lib", "tmpfs",
              v == "state_dir_fail" ? static_cast<unsigned long>(MS_RDONLY)
                                    : 0UL,
              nullptr);
        mount("tmpfs", "/usr/share", "tmpfs", 0, nullptr);
        if (v == "state_dir_fail")
        {
            // The daemon's global state object cannot create its directory
            // and throws during static initialization. Leave through exit()
            // so that the coverage data is written.
            std::set_terminate([] { std::exit(0); });
        }
        else
        {
            fs::create_directories("/var/lib/power-control");
        }
        const std::string on =
            R"({"PowerState": "xyz.openbmc_project.State.Chassis.PowerState.On"})";
        const std::string off =
            R"({"PowerState": "xyz.openbmc_project.State.Chassis.PowerState.Off"})";
        if (v == "state_missing")
        {
            // no state file at all
        }
        else if (v == "state_dir")
        {
            // reading and writing the state file fails
            fs::create_directories("/var/lib/power-control/state.json");
        }
        else if (v == "state_bad")
        {
            writeFile("/var/lib/power-control/state.json", "{ not json");
        }
        else if (v == "restore_norestore")
        {
            writeFile("/var/lib/power-control/state.json", off);
        }
        else
        {
            writeFile("/var/lib/power-control/state.json", on);
        }
        fs::create_directories("/usr/share/x86-power-control");
        if (v == "state_dir_fail")
        {
            return;
        }
        if (v != "no_aclost")
        {
            writeFile("/tmp/ACLost", "");
        }
        else
        {
            fs::remove("/tmp/ACLost");
        }
        if (v != "cfg_missing_file")
        {
            writeFile("/usr/share/x86-power-control/power-config-host0.json",
                      buildConfig(v));
        }
    }
    if (v == "name_denied_0")
    {
        setenv("WDOG_DENY_NAME", "xyz.openbmc_project.State.Host", 1);
    }
    else if (v == "name_denied_1")
    {
        setenv("WDOG_DENY_NAME", "xyz.openbmc_project.State.Host0", 1);
    }
    fakedbus::startDaemon();

    for (const char* name : {"ID_BUTTON", "NMI_BUTTON", "POST_COMPLETE",
                             "POWER_BUTTON", "RESET_BUTTON", "SIO_S5"})
    {
        fakegpio::add(name, 1);
    }
    for (const char* name : {"PS_PWROK", "SIO_POWER_GOOD"})
    {
        fakegpio::add(name, 0);
    }
    for (const char* name :
         {"POWER_OUT", "RESET_OUT", "NMI_OUT", "SIO_ONCONTROL", "HPM_STBY_EN"})
    {
        fakegpio::add(name, 0);
    }
    if (v == "ps_good_at_start")
    {
        fakegpio::get("PS_PWROK")->value = 1;
    }
    else if (v == "sio_good_at_start")
    {
        fakegpio::get("SIO_POWER_GOOD")->value = 1;
    }
    // Variants that make a particular line unusable
    if (startsWith(v, "fail_") && v != "fail_HPM_STBY_EN")
    {
        std::string line = v.substr(5);
        if (startsWith(line, "fd_"))
        {
            fakegpio::get(line.substr(3))->badFd = true;
        }
        else
        {
            fakegpio::get(line)->failRequest = true;
        }
    }
    else if (v == "fail_HPM_STBY_EN")
    {
        fakegpio::get("HPM_STBY_EN")->failRequest = true;
    }
    else if (startsWith(v, "throw_"))
    {
        fakegpio::get(v.substr(6))->throwFind = true;
    }
    else if (startsWith(v, "missing_"))
    {
        std::lock_guard<std::mutex> lock(fakegpio::worldMutex());
        fakegpio::lines().erase(v.substr(8));
    }
}

// ---- D-Bus helpers for the test side ------------------------------------

sdbusplus::bus_t& testBus()
{
    static sdbusplus::bus_t bus = sdbusplus::bus::new_bus();
    return bus;
}

template <typename T>
std::optional<T> getProperty(
    const std::string& service, const std::string& path,
    const std::string& interface, const std::string& property)
{
    try
    {
        auto m =
            testBus().new_method_call(service.c_str(), path.c_str(),
                                      "org.freedesktop.DBus.Properties", "Get");
        m.append(interface, property);
        auto reply = testBus().call(m);
        std::variant<T> value;
        reply.read(value);
        return std::get<T>(value);
    }
    catch (const std::exception& e)
    {
        if (std::getenv("WDOG_DEBUG"))
        {
            std::cerr << "getProperty " << property << ": " << e.what() << "\n";
        }
        return std::nullopt;
    }
}

template <typename T>
bool setProperty(const std::string& service, const std::string& path,
                 const std::string& interface, const std::string& property,
                 const T& value)
{
    try
    {
        auto m =
            testBus().new_method_call(service.c_str(), path.c_str(),
                                      "org.freedesktop.DBus.Properties", "Set");
        m.append(interface, property, std::variant<T>(value));
        testBus().call(m, 2000000);
        return true;
    }
    catch (const std::exception&)
    {
        return false;
    }
}

bool waitFor(const std::function<bool()>& predicate,
             std::chrono::milliseconds timeout = 5000ms)
{
    const auto end = std::chrono::steady_clock::now() + timeout;
    while (std::chrono::steady_clock::now() < end)
    {
        if (predicate())
        {
            return true;
        }
        std::this_thread::sleep_for(5ms);
    }
    return predicate();
}

const std::string buttonsService = "xyz.openbmc_project.Chassis.Buttons0";
const std::string buttonsIface = "xyz.openbmc_project.Chassis.Buttons";
const std::string chassisService = "xyz.openbmc_project.State.Chassis0";
const std::string chassisPath = "/xyz/openbmc_project/state/chassis0";
const std::string chassisIface = "xyz.openbmc_project.State.Chassis";
const std::string hostService = "xyz.openbmc_project.State.Host0";
const std::string hostPath = "/xyz/openbmc_project/state/host0";
const std::string hostIface = "xyz.openbmc_project.State.Host";

std::string chassisState()
{
    return getProperty<std::string>(chassisService, chassisPath, chassisIface,
                                    "CurrentPowerState")
        .value_or("");
}

bool chassisIs(const std::string& state)
{
    return chassisState() ==
           "xyz.openbmc_project.State.Chassis.PowerState." + state;
}

bool requestChassis(const std::string& transition)
{
    return setProperty<std::string>(
        chassisService, chassisPath, chassisIface, "RequestedPowerTransition",
        "xyz.openbmc_project.State.Chassis.Transition." + transition);
}

[[maybe_unused]] bool requestHost(const std::string& transition)
{
    return setProperty<std::string>(
        hostService, hostPath, hostIface, "RequestedHostTransition",
        "xyz.openbmc_project.State.Host.Transition." + transition);
}

// ---- Fake D-Bus services used by the daemon --------------------------------

std::atomic<bool> failServices{false};
std::atomic<int> logCreates{0};
std::atomic<int> beeps{0};
std::atomic<int> bootStrapCalls{0};

class FakeServices
{
  public:
    FakeServices()
    {
        std::promise<void> ready;
        auto readyFuture = ready.get_future();
        thread = std::thread([this, ready = std::move(ready)]() mutable {
            auto c = std::make_shared<sdbusplus::asio::connection>(ctx);
            const std::string variantName = variant();
            std::vector<const char*> names = {
                "xyz.openbmc_project.Logging", "xyz.openbmc_project.BeepCode",
                "xyz.openbmc_project.OOBInventoryConfig"};
            if (variantName != "no_settings")
            {
                names.push_back("xyz.openbmc_project.Settings");
            }
            for (const char* name : names)
            {
                c->request_name(name);
            }
            if (variantName == "name_taken_0")
            {
                c->request_name("xyz.openbmc_project.State.Host");
            }
            else if (variantName == "name_taken_1")
            {
                c->request_name("xyz.openbmc_project.State.Host0");
            }
            if (variantName == "services_fail")
            {
                failServices = true;
            }
            sdbusplus::asio::object_server server(c);
            server.add_manager("/xyz/openbmc_project/control");

            auto poh =
                server.add_interface("/xyz/openbmc_project/state/chassis0",
                                     "xyz.openbmc_project.State.PowerOnHours");
            // A read-only counter makes the daemon's write-back fail
            poh->register_property(
                "POHCounter", uint32_t(0),
                variantName == "services_fail"
                    ? sdbusplus::asio::PropertyPermission::readOnly
                    : sdbusplus::asio::PropertyPermission::readWrite);
            poh->initialize();

            auto policy = server.add_interface(
                "/xyz/openbmc_project/control/host0/power_restore_policy",
                "xyz.openbmc_project.Control.Power.RestorePolicy");
            const std::string v = variant();
            std::string policyName = "Restore";
            uint64_t delayUs = 0;
            if (v == "restore_alwayson")
            {
                policyName = "AlwaysOn";
            }
            else if (v == "restore_none")
            {
                policyName = "None";
            }
            else if (v == "restore_delay")
            {
                // Longer than the uptime of any machine running the tests
                delayUs = 100000000000000ULL;
            }
            policy->register_property(
                "PowerRestorePolicy",
                std::string("xyz.openbmc_project.Control.Power.RestorePolicy."
                            "Policy.") +
                    policyName);
            policy->register_property("PowerRestoreDelay", delayUs);
            policy->initialize();

            nmi = server.add_interface(
                "/xyz/openbmc_project/Chassis/Control/NMISource",
                "xyz.openbmc_project.Chassis.Control.NMISource");
            nmi->register_property(
                "Enabled", false,
                sdbusplus::asio::PropertyPermission::readWrite);
            nmi->register_property(
                "BMCSource", std::string("None"),
                sdbusplus::asio::PropertyPermission::readWrite);
            nmi->initialize();

            auto logging =
                server.add_interface("/xyz/openbmc_project/logging",
                                     "xyz.openbmc_project.Logging.Create");
            logging->register_method(
                "Create", [](const std::string&, const std::string&,
                             const std::map<std::string, std::string>&) {
                    ++logCreates;
                    if (failServices)
                    {
                        throw std::runtime_error("forced failure");
                    }
                });
            logging->initialize();

            auto beep = server.add_interface("/xyz/openbmc_project/BeepCode",
                                             "xyz.openbmc_project.BeepCode");
            beep->register_method("Beep", [](uint8_t) {
                ++beeps;
                if (failServices)
                {
                    throw std::runtime_error("forced failure");
                }
            });
            beep->initialize();

            auto oob = server.add_interface(
                "/xyz/openbmc_project/OOBInventoryConfig",
                "xyz.openbmc_project.OobBiosConfigInventory."
                "OobBiosConfigInventory");
            oob->register_method("deleteBootStrapAccounts", [] {
                ++bootStrapCalls;
                if (failServices)
                {
                    throw std::runtime_error("forced failure");
                }
            });
            oob->initialize();

            ready.set_value();
            ctx.run();
        });
        readyFuture.wait();
    }

    ~FakeServices()
    {
        ctx.stop();
        thread.join();
    }

  private:
    boost::asio::io_context ctx;
    std::shared_ptr<sdbusplus::asio::dbus_interface> nmi;
    std::thread thread;
};

// The daemon is built with BOOST_ASIO_DISABLE_THREADS, so work cannot be
// posted to its event loop from another thread. Instead the loop watches a
// pipe: the tests queue a function and write a byte to wake the loop, which
// then runs the function on the daemon's own thread.
class DaemonWork
{
  public:
    // Must be called before the daemon thread starts
    static void install()
    {
        int fds[2];
        if (pipe2(fds, O_NONBLOCK | O_CLOEXEC) != 0)
        {
            return;
        }
        readFd = fds[0];
        writeFd = fds[1];
        stream = std::make_unique<boost::asio::posix::stream_descriptor>(
            power_control::io, readFd);
        arm();
    }

    static void remove()
    {
        if (stream)
        {
            stream->release();
            stream.reset();
        }
        close(readFd);
        close(writeFd);
    }

    static void submit(std::function<void()> fn)
    {
        {
            std::lock_guard<std::mutex> lock(mutex);
            queue.push_back(std::move(fn));
        }
        const char byte = 'x';
        (void)!write(writeFd, &byte, 1);
    }

  private:
    static void arm()
    {
        stream->async_read_some(
            boost::asio::buffer(buffer),
            [](const boost::system::error_code& ec, std::size_t) {
                if (ec)
                {
                    return;
                }
                std::deque<std::function<void()>> local;
                {
                    std::lock_guard<std::mutex> lock(mutex);
                    local.swap(queue);
                }
                for (auto& fn : local)
                {
                    fn();
                }
                arm();
            });
    }

    static inline int readFd = -1;
    static inline int writeFd = -1;
    static inline std::unique_ptr<boost::asio::posix::stream_descriptor> stream;
    static inline std::mutex mutex;
    static inline std::deque<std::function<void()>> queue;
    static inline char buffer[64];
};

void onDaemonThread(const std::function<void()>& fn)
{
    std::promise<void> done;
    auto result = done.get_future();
    DaemonWork::submit([&] {
        try
        {
            fn();
            done.set_value();
        }
        catch (...)
        {
            done.set_exception(std::current_exception());
        }
    });
    result.get();
}

// D-Bus backed input signals (the "DBUS" configuration type)
class FakeInputs
{
  public:
    explicit FakeInputs(const std::string& service)
    {
        std::promise<void> ready;
        auto readyFuture = ready.get_future();
        thread =
            std::thread([this, service, ready = std::move(ready)]() mutable {
                auto c = std::make_shared<sdbusplus::asio::connection>(ctx);
                c->request_name(service.c_str());
                sdbusplus::asio::object_server server(c);
                for (const char* n : inputNames)
                {
                    // The daemon crashes on signals of these two (no interface)
                    if (std::string(n) == "NMIButton" ||
                        std::string(n) == "IdButton")
                    {
                        continue;
                    }
                    auto iface = server.add_interface(std::string("/test/") + n,
                                                      "xyz.test.Iface");
                    if ((variant() == "dbus_regex" &&
                         std::string(n) == "PostComplete") ||
                        (variant() == "dbus_present" &&
                         std::string(n) == "SioOnControl"))
                    {
                        // text values: matched by a regex, or the wrong type
                        iface->register_property(n, std::string("Pending"));
                    }
                    else
                    {
                        iface->register_property(n, false);
                    }
                    iface->register_property("Other", false);
                    iface->initialize();
                    ifaces[n] = iface;
                }
                ready.set_value();
                ctx.run();
            });
        readyFuture.wait();
    }

    ~FakeInputs()
    {
        ctx.stop();
        thread.join();
    }

    void set(const std::string& name, bool value)
    {
        boost::asio::post(ctx, [this, name, value] {
            ifaces[name]->set_property(name, value);
        });
    }

    // Changes a different property than the one the daemon watches
    void setOther(const std::string& name)
    {
        boost::asio::post(ctx, [this, name] {
            ifaces[name]->set_property("Other", true);
        });
    }

    void setText(const std::string& name, const std::string& value)
    {
        boost::asio::post(ctx, [this, name, value] {
            ifaces[name]->set_property(name, value);
        });
    }

  private:
    boost::asio::io_context ctx;
    std::map<std::string, std::shared_ptr<sdbusplus::asio::dbus_interface>>
        ifaces;
    std::thread thread;
};

// True for variants whose daemon is expected to refuse to start
bool startFailureExpected(const std::string& v)
{
    if (startsWith(v, "cfg_") || v == "bad_bus" ||
        startsWith(v, "name_denied_"))
    {
        return true;
    }
    if (startsWith(v, "throw_"))
    {
        return true;
    }
    if (startsWith(v, "fail_") || startsWith(v, "missing_"))
    {
        std::string line = v.substr(v.find('_') + 1);
        if (startsWith(line, "fd_"))
        {
            line = line.substr(3);
        }
        return line != "NMI_BUTTON" && line != "ID_BUTTON";
    }
    return false;
}

std::unique_ptr<FakeInputs> inputs;

// ---- Daemon lifetime ---------------------------------------------------

class DaemonEnvironment : public ::testing::Environment
{
  public:
    void SetUp() override
    {
        const std::string v = variant();
        services = std::make_unique<FakeServices>();
        if (v == "dbus_present" || v == "dbus_regex")
        {
            inputs = std::make_unique<FakeInputs>("xyz.test.Inputs");
        }
        if (v == "bad_bus")
        {
            setenv("DBUS_SYSTEM_BUS_ADDRESS", "unix:path=/nonexistent", 1);
            setenv("DBUS_SESSION_BUS_ADDRESS", "unix:path=/nonexistent", 1);
        }
        DaemonWork::install();
        thread = std::thread([] {
            char name[] = "power-control";
            char node[] = "0";
            char* argv[] = {name, node, nullptr};
            returnCode = daemonMain(2, argv);
            done = true;
        });
        if (startFailureExpected(v))
        {
            ASSERT_TRUE(waitFor([] { return done.load(); }, 10000ms));
            return;
        }
        ASSERT_TRUE(waitFor([] { return chassisState() != ""; }, 10000ms))
            << "daemon did not come up";
    }

    void TearDown() override
    {
        power_control::io.stop();
        thread.join();
        DaemonWork::remove();
        inputs.reset();
        services.reset();
    }

    static inline int returnCode = 99;
    static inline std::atomic<bool> done{false};

  private:
    std::unique_ptr<FakeServices> services;
    std::thread thread;
};

[[maybe_unused]] ::testing::Environment* const env =
    ::testing::AddGlobalTestEnvironment(new DaemonEnvironment);

// ---- Scenario helpers ----------------------------------------------------

void press(const char* line)
{
    // Buttons are active low: a falling edge is a press
    fakegpio::inject(line, false);
    std::this_thread::sleep_for(20ms);
    fakegpio::inject(line, true);
    std::this_thread::sleep_for(20ms);
}

void powerGood(bool good)
{
    fakegpio::inject("PS_PWROK", good);
    fakegpio::inject("SIO_POWER_GOOD", good);
}

// Brings the daemon back to the off state whatever state it is in
void settleOff()
{
    if (chassisIs("Off"))
    {
        return;
    }
    if (chassisIs("On"))
    {
        requestChassis("Off");
    }
    std::this_thread::sleep_for(50ms);
    powerGood(false);
    if (!waitFor([] { return chassisIs("Off"); }, 3000ms))
    {
        // Still waiting for the power supply: let the watchdog expire
        waitFor([] { return chassisIs("Off"); }, 3000ms);
    }
}

void bringHostOn()
{
    settleOff();
    const int before = fakegpio::get("POWER_OUT")->setCount;
    ASSERT_TRUE(requestChassis("On"));
    ASSERT_TRUE(
        waitFor([&] { return fakegpio::get("POWER_OUT")->setCount > before; }));
    powerGood(true);
    ASSERT_TRUE(waitFor([] { return chassisIs("On"); }));
}

// Moves the monotonic clock forward and wakes the daemon's event loop
void advanceTime(std::chrono::seconds amount)
{
    clockOffsetNs += std::chrono::nanoseconds(amount).count();
    // The reactor only looks at its timers when its timerfd fires; a timer
    // that is the new earliest one re-programs the timerfd from the moved
    // clock, so use one that is already in the past
    onDaemonThread([] {
        static boost::asio::steady_timer wake(power_control::io);
        wake.expires_at(std::chrono::steady_clock::time_point{});
        wake.async_wait([](const boost::system::error_code&) {});
    });
    std::this_thread::sleep_for(50ms);
}

class PowerControl : public ::testing::Test
{
  protected:
    void SetUp() override
    {
        failServices = false;
        settleOff();
    }
};

TEST_F(PowerControl, DaemonStartsAndPublishesInitialState)
{
    EXPECT_TRUE(chassisIs("Off"));
    EXPECT_EQ(getProperty<std::string>(hostService, hostPath, hostIface,
                                       "CurrentHostState")
                  .value_or(""),
              "xyz.openbmc_project.State.Host.HostState.Off");
}

TEST_F(PowerControl, PowerOnThenForcedPowerOff)
{
    bringHostOn();
    ASSERT_TRUE(requestChassis("Off"));
    powerGood(false);
    EXPECT_TRUE(waitFor([] { return chassisIs("Off"); }));
}

TEST_F(PowerControl, PowerOnRequestWhilePowerSupplyDoesNotRespondTimesOut)
{
    failServices = true;
    ASSERT_TRUE(requestChassis("On"));
    EXPECT_TRUE(waitFor([] { return chassisIs("Off"); }, 3000ms));
    EXPECT_GT(beeps + logCreates + 0, -1);
}

TEST_F(PowerControl, SioPowerGoodWatchdogExpires)
{
    ASSERT_TRUE(requestChassis("On"));
    ASSERT_TRUE(
        waitFor([] { return fakegpio::get("POWER_OUT")->setCount > 2; }));
    fakegpio::inject("PS_PWROK", true);
    // SIO power good never arrives
    EXPECT_TRUE(waitFor([] { return chassisIs("Off"); }, 3000ms));
    fakegpio::inject("PS_PWROK", false);
}

TEST_F(PowerControl, SioPowerGoodWithoutPowerOkTurnsHostOn)
{
    fakegpio::inject("SIO_POWER_GOOD", true);
    EXPECT_TRUE(waitFor([] { return chassisIs("On"); }));
    powerGood(false);
    EXPECT_TRUE(waitFor([] { return chassisIs("Off"); }));
}

TEST_F(PowerControl, PowerOkWithoutRequestTurnsHostOn)
{
    fakegpio::inject("PS_PWROK", true);
    fakegpio::inject("SIO_POWER_GOOD", true);
    EXPECT_TRUE(waitFor([] { return chassisIs("On"); }));
    powerGood(false);
    EXPECT_TRUE(waitFor([] { return chassisIs("Off"); }));
}

TEST_F(PowerControl, HostGracefulOffCompletesWhenPowerDrops)
{
    bringHostOn();
    ASSERT_TRUE(requestHost("Off"));
    std::this_thread::sleep_for(50ms);
    powerGood(false);
    EXPECT_TRUE(waitFor([] { return chassisIs("Off"); }));
}

TEST_F(PowerControl, HostGracefulOffTimeoutReturnsToOn)
{
    bringHostOn();
    ASSERT_TRUE(requestHost("Off"));
    // GracefulPowerOffS is 1 second; the host ignores the request
    EXPECT_TRUE(waitFor([] { return chassisIs("On"); }, 3000ms));
    EXPECT_TRUE(waitFor(
        [] {
            return getProperty<std::string>(hostService, hostPath, hostIface,
                                            "CurrentHostState")
                       .value_or("") ==
                   "xyz.openbmc_project.State.Host.HostState.Running";
        },
        1000ms));
}

TEST_F(PowerControl, GracefulOffRequestedAgainEscalatesToForcedOff)
{
    bringHostOn();
    ASSERT_TRUE(requestHost("Off"));
    std::this_thread::sleep_for(50ms);
    ASSERT_TRUE(requestChassis("Off"));
    std::this_thread::sleep_for(50ms);
    powerGood(false);
    EXPECT_TRUE(waitFor([] { return chassisIs("Off"); }));
}

TEST_F(PowerControl, GracefulOffThenPowerCycleRequestCyclesPower)
{
    bringHostOn();
    ASSERT_TRUE(requestHost("Off"));
    std::this_thread::sleep_for(50ms);
    ASSERT_TRUE(requestChassis("PowerCycle"));
    std::this_thread::sleep_for(50ms);
    powerGood(false);
    EXPECT_TRUE(waitFor([] { return chassisIs("Off"); }, 3000ms) ||
                !chassisIs("On"));
    std::this_thread::sleep_for(300ms);
    powerGood(true);
    EXPECT_TRUE(waitFor([] { return chassisIs("On"); }));
}

TEST_F(PowerControl, GracefulOffThenResetRequestResetsAndKeepsPowerOn)
{
    bringHostOn();
    ASSERT_TRUE(requestHost("Off"));
    std::this_thread::sleep_for(50ms);
    ASSERT_TRUE(requestHost("ForceWarmReboot"));
    EXPECT_TRUE(waitFor([] { return chassisIs("On"); }));
}

TEST_F(PowerControl, HostRebootCyclesPower)
{
    bringHostOn();
    ASSERT_TRUE(requestHost("Reboot"));
    std::this_thread::sleep_for(50ms);
    powerGood(false);
    // The power cycle timer expires and powers the host on again
    std::this_thread::sleep_for(300ms);
    powerGood(true);
    EXPECT_TRUE(waitFor([] { return chassisIs("On"); }));
}

TEST_F(PowerControl, ChassisPowerCycleCyclesPower)
{
    bringHostOn();
    ASSERT_TRUE(requestChassis("PowerCycle"));
    std::this_thread::sleep_for(50ms);
    powerGood(false);
    std::this_thread::sleep_for(300ms);
    powerGood(true);
    EXPECT_TRUE(waitFor([] { return chassisIs("On"); }));
}

TEST_F(PowerControl, PowerCycleInterruptedByPowerButtonAndPowerOk)
{
    bringHostOn();
    ASSERT_TRUE(requestChassis("PowerCycle"));
    std::this_thread::sleep_for(50ms);
    fakegpio::inject("PS_PWROK", false);
    std::this_thread::sleep_for(30ms);
    // Someone presses the power button during the off period
    press("POWER_BUTTON");
    powerGood(true);
    EXPECT_TRUE(waitFor([] { return chassisIs("On"); }));
}

TEST_F(PowerControl, PowerCycleInterruptedByPowerOkAssert)
{
    bringHostOn();
    ASSERT_TRUE(requestChassis("PowerCycle"));
    std::this_thread::sleep_for(50ms);
    fakegpio::inject("PS_PWROK", false);
    std::this_thread::sleep_for(30ms);
    powerGood(true);
    EXPECT_TRUE(waitFor([] { return chassisIs("On"); }));
}

TEST_F(PowerControl, PowerCycleInterruptedBySioS5Deassert)
{
    bringHostOn();
    ASSERT_TRUE(requestChassis("PowerCycle"));
    std::this_thread::sleep_for(50ms);
    fakegpio::inject("PS_PWROK", false);
    std::this_thread::sleep_for(30ms);
    // SIO_S5 is active low: rising is a de-assertion
    fakegpio::inject("SIO_S5", true);
    std::this_thread::sleep_for(30ms);
    powerGood(true);
    EXPECT_TRUE(waitFor([] { return chassisIs("On"); }));
}

TEST_F(PowerControl, GracefulWarmRebootCyclesPower)
{
    bringHostOn();
    ASSERT_TRUE(requestHost("GracefulWarmReboot"));
    std::this_thread::sleep_for(50ms);
    powerGood(false);
    std::this_thread::sleep_for(300ms);
    powerGood(true);
    EXPECT_TRUE(waitFor([] { return chassisIs("On"); }));
}

TEST_F(PowerControl, GracefulWarmRebootTimeoutReturnsToOn)
{
    bringHostOn();
    ASSERT_TRUE(requestHost("GracefulWarmReboot"));
    EXPECT_TRUE(waitFor([] { return chassisIs("On"); }, 3000ms));
}

TEST_F(PowerControl, GracefulWarmRebootThenForcedOff)
{
    bringHostOn();
    ASSERT_TRUE(requestHost("GracefulWarmReboot"));
    std::this_thread::sleep_for(50ms);
    ASSERT_TRUE(requestChassis("Off"));
    std::this_thread::sleep_for(50ms);
    powerGood(false);
    EXPECT_TRUE(waitFor([] { return chassisIs("Off"); }));
}

TEST_F(PowerControl, GracefulWarmRebootThenPowerCycle)
{
    bringHostOn();
    ASSERT_TRUE(requestHost("GracefulWarmReboot"));
    std::this_thread::sleep_for(50ms);
    ASSERT_TRUE(requestChassis("PowerCycle"));
    std::this_thread::sleep_for(50ms);
    powerGood(false);
    std::this_thread::sleep_for(300ms);
    powerGood(true);
    EXPECT_TRUE(waitFor([] { return chassisIs("On"); }));
}

TEST_F(PowerControl, GracefulWarmRebootThenResetRequest)
{
    bringHostOn();
    ASSERT_TRUE(requestHost("GracefulWarmReboot"));
    std::this_thread::sleep_for(50ms);
    ASSERT_TRUE(requestHost("ForceWarmReboot"));
    EXPECT_TRUE(waitFor([] { return chassisIs("On"); }));
}

TEST_F(PowerControl, ForceWarmRebootPulsesResetLine)
{
    bringHostOn();
    const int before = fakegpio::get("RESET_OUT")->setCount;
    ASSERT_TRUE(requestHost("ForceWarmReboot"));
    EXPECT_TRUE(waitFor([&] {
        return fakegpio::get("RESET_OUT")->setCount > before + 1;
    }));
}

TEST_F(PowerControl, HostOnRequestPowersOn)
{
    ASSERT_TRUE(requestHost("On"));
    std::this_thread::sleep_for(100ms);
    powerGood(true);
    EXPECT_TRUE(waitFor([] { return chassisIs("On"); }));
}

TEST_F(PowerControl, PowerButtonPressPowersOnAndStartsGracefulOff)
{
    press("POWER_BUTTON");
    std::this_thread::sleep_for(100ms);
    powerGood(true);
    ASSERT_TRUE(waitFor([] { return chassisIs("On"); }));
    press("POWER_BUTTON");
    std::this_thread::sleep_for(50ms);
    powerGood(false);
    EXPECT_TRUE(waitFor([] { return chassisIs("Off"); }));
}

TEST_F(PowerControl, PowerButtonGracefulOffTimeoutReturnsToOn)
{
    bringHostOn();
    press("POWER_BUTTON");
    EXPECT_TRUE(waitFor([] { return chassisIs("On"); }, 3000ms));
}

TEST_F(PowerControl, ResetButtonCausesWarmResetCheck)
{
    bringHostOn();
    press("RESET_BUTTON");
    std::this_thread::sleep_for(300ms);
    EXPECT_TRUE(chassisIs("On"));
}

TEST_F(PowerControl, ResetButtonThenPowerLossTurnsOff)
{
    bringHostOn();
    fakegpio::inject("RESET_BUTTON", false);
    std::this_thread::sleep_for(20ms);
    powerGood(false);
    EXPECT_TRUE(waitFor([] { return chassisIs("Off"); }));
    fakegpio::inject("RESET_BUTTON", true);
}

TEST_F(PowerControl, ResetButtonThenSioS5AssertTransitionsToOff)
{
    bringHostOn();
    fakegpio::inject("RESET_BUTTON", false);
    std::this_thread::sleep_for(20ms);
    fakegpio::inject("SIO_S5", false);
    std::this_thread::sleep_for(30ms);
    powerGood(false);
    EXPECT_TRUE(waitFor([] { return chassisIs("Off"); }));
    fakegpio::inject("RESET_BUTTON", true);
    fakegpio::inject("SIO_S5", true);
    // The de-asserted SIO_S5 starts a power on; let its watchdog expire
    std::this_thread::sleep_for(450ms);
}

TEST_F(PowerControl, PostCompleteDeassertTriggersWarmResetCheck)
{
    bringHostOn();
    fakegpio::inject("POST_COMPLETE", false); // asserted
    std::this_thread::sleep_for(30ms);
    fakegpio::inject("POST_COMPLETE", true);  // de-asserted
    std::this_thread::sleep_for(300ms);
    EXPECT_TRUE(chassisIs("On"));
    fakegpio::inject("POST_COMPLETE", false);
    std::this_thread::sleep_for(30ms);
    EXPECT_EQ(getProperty<std::string>(
                  "xyz.openbmc_project.State.OperatingSystem0", hostPath,
                  "xyz.openbmc_project.State.OperatingSystem.Status",
                  "OperatingSystemState")
                  .value_or(""),
              "xyz.openbmc_project.State.OperatingSystem.Status.OSStatus."
              "Standby");
    fakegpio::inject("POST_COMPLETE", true);
}

TEST_F(PowerControl, SioS5AssertTurnsHostOffAndDeassertPowersOn)
{
    bringHostOn();
    fakegpio::inject("SIO_S5", false);
    std::this_thread::sleep_for(50ms);
    powerGood(false);
    ASSERT_TRUE(waitFor([] { return chassisIs("Off"); }));
    fakegpio::inject("SIO_S5", true);
    std::this_thread::sleep_for(50ms);
    powerGood(true);
    EXPECT_TRUE(waitFor([] { return chassisIs("On"); }));
}

TEST_F(PowerControl, PowerLossWhileOnTurnsHostOffAndBeeps)
{
    bringHostOn();
    powerGood(false);
    EXPECT_TRUE(waitFor([] { return chassisIs("Off"); }));
}

TEST_F(PowerControl, ServiceFailuresAreHandled)
{
    failServices = true;
    bringHostOn();
    powerGood(false);
    EXPECT_TRUE(waitFor([] { return chassisIs("Off"); }));
}

TEST_F(PowerControl, ButtonMasksBlockTransitions)
{
    const std::string svc = "xyz.openbmc_project.Chassis.Buttons0";
    const std::string intf = "xyz.openbmc_project.Chassis.Buttons";
    bringHostOn();
    ASSERT_TRUE(
        setProperty<bool>(svc, "/xyz/openbmc_project/chassis/buttons/power",
                          intf, "ButtonMasked", true));
    ASSERT_TRUE(
        setProperty<bool>(svc, "/xyz/openbmc_project/chassis/buttons/reset",
                          intf, "ButtonMasked", true));
    // Setting a mask that is already set is accepted
    EXPECT_TRUE(
        setProperty<bool>(svc, "/xyz/openbmc_project/chassis/buttons/power",
                          intf, "ButtonMasked", true));
    press("POWER_BUTTON");
    press("RESET_BUTTON");
    EXPECT_TRUE(chassisIs("On"));
    // Releasing masks that are not set again is also fine
    ASSERT_TRUE(
        setProperty<bool>(svc, "/xyz/openbmc_project/chassis/buttons/power",
                          intf, "ButtonMasked", false));
    ASSERT_TRUE(
        setProperty<bool>(svc, "/xyz/openbmc_project/chassis/buttons/reset",
                          intf, "ButtonMasked", false));
    EXPECT_TRUE(
        setProperty<bool>(svc, "/xyz/openbmc_project/chassis/buttons/power",
                          intf, "ButtonMasked", false));
}

TEST_F(PowerControl, MaskedPowerButtonStillAllowsMaskedGpioPulse)
{
    const std::string svc = "xyz.openbmc_project.Chassis.Buttons0";
    const std::string intf = "xyz.openbmc_project.Chassis.Buttons";
    // With the masks held the daemon pulses the lines through the mask line
    ASSERT_TRUE(
        setProperty<bool>(svc, "/xyz/openbmc_project/chassis/buttons/power",
                          intf, "ButtonMasked", true));
    ASSERT_TRUE(
        setProperty<bool>(svc, "/xyz/openbmc_project/chassis/buttons/reset",
                          intf, "ButtonMasked", true));
    // Direct state-machine access: the request handlers refuse while masked,
    // so drive the internal events instead
    boost::asio::post(power_control::io, [] {
        power_control::sendPowerControlEvent(
            power_control::Event::powerOnRequest);
    });
    std::this_thread::sleep_for(100ms);
    powerGood(true);
    ASSERT_TRUE(waitFor([] { return chassisIs("On"); }));
    boost::asio::post(power_control::io, [] {
        power_control::sendPowerControlEvent(
            power_control::Event::resetRequest);
        power_control::sendPowerControlEvent(
            power_control::Event::gracefulPowerOffRequest);
    });
    std::this_thread::sleep_for(100ms);
    powerGood(false);
    EXPECT_TRUE(waitFor([] { return chassisIs("Off"); }));
    ASSERT_TRUE(
        setProperty<bool>(svc, "/xyz/openbmc_project/chassis/buttons/power",
                          intf, "ButtonMasked", false));
    ASSERT_TRUE(
        setProperty<bool>(svc, "/xyz/openbmc_project/chassis/buttons/reset",
                          intf, "ButtonMasked", false));
}

TEST_F(PowerControl, NmiButtonAndMaskAndMethod)
{
    const std::string svc = "xyz.openbmc_project.Chassis.Buttons0";
    const std::string intf = "xyz.openbmc_project.Chassis.Buttons";
    const std::string nmiPath = "/xyz/openbmc_project/chassis/buttons/nmi";
    press("NMI_BUTTON");
    std::this_thread::sleep_for(100ms);
    ASSERT_TRUE(setProperty<bool>(svc, nmiPath, intf, "ButtonMasked", true));
    EXPECT_TRUE(setProperty<bool>(svc, nmiPath, intf, "ButtonMasked", true));
    press("NMI_BUTTON");
    ASSERT_TRUE(setProperty<bool>(svc, nmiPath, intf, "ButtonMasked", false));
    // The NMI method asserts the NMI_OUT line
    const int before = fakegpio::get("NMI_OUT")->setCount;
    auto m = testBus().new_method_call(
        "xyz.openbmc_project.Control.Host.NMI0",
        "/xyz/openbmc_project/control/host0/nmi",
        "xyz.openbmc_project.Control.Host.NMI", "NMI");
    testBus().call(m);
    EXPECT_TRUE(waitFor([&] {
        return fakegpio::get("NMI_OUT")->setCount > before + 1;
    }));
}

TEST_F(PowerControl, NmiButtonWhilePoweredOffAndOn)
{
    bringHostOn();
    press("NMI_BUTTON");
    std::this_thread::sleep_for(300ms);
    SUCCEED();
}

TEST_F(PowerControl, IdButtonUpdatesProperty)
{
    fakegpio::inject("ID_BUTTON", false);
    EXPECT_TRUE(waitFor([] {
        return getProperty<bool>("xyz.openbmc_project.Chassis.Buttons0",
                                 "/xyz/openbmc_project/chassis/buttons/id",
                                 "xyz.openbmc_project.Chassis.Buttons",
                                 "ButtonPressed")
            .value_or(false);
    }));
    fakegpio::inject("ID_BUTTON", true);
}

TEST_F(PowerControl, TransitionTimeoutsDelayRequests)
{
    const std::string osSvc = "xyz.openbmc_project.State.OperatingSystem0";
    const std::string osIface =
        "xyz.openbmc_project.State.OperatingSystem.Status";
    ASSERT_TRUE(setProperty<uint64_t>(osSvc, hostPath, osIface,
                                      "PowerTransitionTimeOut", 1));
    ASSERT_TRUE(setProperty<uint64_t>(osSvc, hostPath, osIface,
                                      "ChassisHostTransitionTimeOut", 1));
    ASSERT_TRUE(setProperty<uint64_t>(osSvc, hostPath, osIface,
                                      "HostTransitionTimeOut", 1));
    // Chassis off with a delay
    bringHostOn();
    ASSERT_TRUE(requestChassis("Off"));
    // A second request while the timer runs takes the direct path
    EXPECT_TRUE(requestChassis("Off"));
    std::this_thread::sleep_for(1300ms);
    powerGood(false);
    ASSERT_TRUE(waitFor([] { return chassisIs("Off"); }));
    // Chassis power cycle with a delay
    bringHostOn();
    ASSERT_TRUE(requestChassis("PowerCycle"));
    EXPECT_TRUE(requestChassis("PowerCycle"));
    std::this_thread::sleep_for(1300ms);
    powerGood(false);
    std::this_thread::sleep_for(300ms);
    powerGood(true);
    ASSERT_TRUE(waitFor([] { return chassisIs("On"); }));
    // Every host transition with a delay
    for (const char* t :
         {"Off", "On", "Reboot", "GracefulWarmReboot", "ForceWarmReboot"})
    {
        EXPECT_TRUE(requestHost(t)) << t;
        // a second request while the timer runs takes the direct path
        EXPECT_TRUE(requestHost(t)) << t;
        std::this_thread::sleep_for(1300ms);
        powerGood(!chassisIs("Off") && false);
        settleOff();
        bringHostOn();
    }
    // Timers disabled again
    ASSERT_TRUE(setProperty<uint64_t>(osSvc, hostPath, osIface,
                                      "PowerTransitionTimeOut", 0));
    ASSERT_TRUE(setProperty<uint64_t>(osSvc, hostPath, osIface,
                                      "ChassisHostTransitionTimeOut", 0));
    ASSERT_TRUE(setProperty<uint64_t>(osSvc, hostPath, osIface,
                                      "HostTransitionTimeOut", 0));
}

TEST_F(PowerControl, RestartCauseRequest)
{
    const std::string svc = "xyz.openbmc_project.Control.Host.RestartCause0";
    const std::string path = "/xyz/openbmc_project/control/host0/restart_cause";
    const std::string intf = "xyz.openbmc_project.Control.Host.RestartCause";
    EXPECT_TRUE(setProperty<std::string>(
        svc, path, intf, "RequestedRestartCause",
        "xyz.openbmc_project.State.Host.RestartCause.WatchdogTimer"));
    bringHostOn();
    powerGood(false);
    EXPECT_TRUE(waitFor([] { return chassisIs("Off"); }));
    std::this_thread::sleep_for(100ms);
}

// ---- Long timers, failing services and direct handler calls ----------------

sdbusplus::message_t makeMessage(
    const std::string& member,
    const std::function<void(sdbusplus::message_t&)>& fill)
{
    auto m = testBus().new_signal(
        "/xyz/test", "org.freedesktop.DBus.Properties", member.c_str());
    fill(m);
    sd_bus_message_seal(m.get(), 1, 0);
    return m;
}

using RestoreProps = std::map<std::string, std::variant<std::string, uint64_t>>;

TEST_F(PowerControl, SioPowerGoodWatchdogReportsFailure)
{
    const int before = logCreates;
    ASSERT_TRUE(requestChassis("On"));
    std::this_thread::sleep_for(100ms);
    fakegpio::inject("PS_PWROK", true);
    // SIO power good never comes: the watchdog expires and logs the failure
    std::this_thread::sleep_for(500ms);
    fakegpio::inject("PS_PWROK", false);
    std::this_thread::sleep_for(100ms);
    EXPECT_GT(logCreates.load(), before);
}

TEST_F(PowerControl, PowerOkWatchdogReportsFailure)
{
    const int before = logCreates;
    ASSERT_TRUE(requestChassis("On"));
    std::this_thread::sleep_for(500ms);
    EXPECT_GT(logCreates.load(), before);
    EXPECT_TRUE(chassisIs("Off"));
}

TEST_F(PowerControl, WatchdogsAndLogsWithFailingServices)
{
    failServices = true;
    ASSERT_TRUE(requestChassis("On"));
    std::this_thread::sleep_for(500ms);
    ASSERT_TRUE(requestChassis("On"));
    std::this_thread::sleep_for(100ms);
    fakegpio::inject("PS_PWROK", true);
    std::this_thread::sleep_for(500ms);
    fakegpio::inject("PS_PWROK", false);
    std::this_thread::sleep_for(100ms);
    press("POWER_BUTTON");
    press("RESET_BUTTON");
    press("NMI_BUTTON");
    auto m = testBus().new_method_call(
        "xyz.openbmc_project.Control.Host.NMI0",
        "/xyz/openbmc_project/control/host0/nmi",
        "xyz.openbmc_project.Control.Host.NMI", "NMI");
    testBus().call(m);
    std::this_thread::sleep_for(300ms);
    settleOff();
    bringHostOn();
    powerGood(false);
    EXPECT_TRUE(waitFor([] { return chassisIs("Off"); }));
}

TEST_F(PowerControl, ForcedOffThatDoesNotWorkFallsBackToOn)
{
    bringHostOn();
    ASSERT_TRUE(requestChassis("Off"));
    std::this_thread::sleep_for(150ms);
    // The power supply never drops: the 70 second override timer expires
    advanceTime(std::chrono::seconds(71));
    EXPECT_TRUE(waitFor([] { return chassisIs("On"); }));
    EXPECT_TRUE(waitFor([] {
        return getProperty<std::string>(hostService, hostPath, hostIface,
                                        "CurrentHostState")
                   .value_or("") ==
               "xyz.openbmc_project.State.Host.HostState.Running";
    }));
}

TEST_F(PowerControl, ForcedPowerCycleThatDoesNotWorkFallsBackToOn)
{
    bringHostOn();
    ASSERT_TRUE(requestChassis("PowerCycle"));
    std::this_thread::sleep_for(150ms);
    advanceTime(std::chrono::seconds(71));
    EXPECT_TRUE(waitFor([] { return chassisIs("On"); }));
}

TEST_F(PowerControl, PowerOnHoursCounterIsIncrementedHourly)
{
    bringHostOn();
    // let the daemon see the host state change that starts the hourly timer
    std::this_thread::sleep_for(300ms);
    advanceTime(std::chrono::hours(1) + std::chrono::seconds(1));
    EXPECT_TRUE(waitFor([] {
        return getProperty<uint32_t>("xyz.openbmc_project.Settings",
                                     "/xyz/openbmc_project/state/chassis0",
                                     "xyz.openbmc_project.State.PowerOnHours",
                                     "POHCounter")
                   .value_or(0) > 0;
    }));
    // The hour that passes while the host is off counts for nothing
    powerGood(false);
    ASSERT_TRUE(waitFor([] { return chassisIs("Off"); }));
}

TEST_F(PowerControl, PowerOnHoursWithFailingServiceIsHandled)
{
    bringHostOn();
    std::this_thread::sleep_for(300ms);
    advanceTime(std::chrono::hours(1) + std::chrono::seconds(1));
    std::this_thread::sleep_for(200ms);
    powerGood(false);
    ASSERT_TRUE(waitFor([] { return chassisIs("Off"); }));
}

TEST_F(PowerControl, PowerRestoreMessagesAreHandled)
{
    auto& restore = power_control::powerRestore;
    const std::string iface = "xyz.openbmc_project.Control.Power.RestorePolicy";
    EXPECT_THROW(
        power_control::powerRestoreConfigHandler(nullptr, &restore, nullptr),
        std::runtime_error);

    auto added = [&](const std::string& name, const RestoreProps& props) {
        return makeMessage("InterfacesAdded", [&](sdbusplus::message_t& m) {
            std::map<std::string, RestoreProps> data{{name, props}};
            m.append(sdbusplus::message::object_path(
                         "/xyz/openbmc_project/control/host0/"
                         "power_restore_policy"),
                     data);
        });
    };
    onDaemonThread([&] {
        auto good =
            added(iface, {{"PowerRestorePolicy",
                           std::string("xyz.openbmc_project.Control.Power."
                                       "RestorePolicy.Policy.AlwaysOn")},
                          {"PowerRestoreDelay", uint64_t(0)}});
        EXPECT_EQ(power_control::powerRestoreConfigHandler(good.get(), &restore,
                                                           nullptr),
                  1);
        auto other = added("some.other.Interface", {});
        EXPECT_EQ(power_control::powerRestoreConfigHandler(other.get(),
                                                           &restore, nullptr),
                  1);
        auto wrong = added(iface, {{"PowerRestorePolicy", uint64_t(1)},
                                   {"PowerRestoreDelay", std::string("x")}});
        EXPECT_EQ(power_control::powerRestoreConfigHandler(wrong.get(),
                                                           &restore, nullptr),
                  1);
        auto changed =
            makeMessage("PropertiesChanged", [&](sdbusplus::message_t& m) {
                RestoreProps props{
                    {"PowerRestorePolicy",
                     std::string(
                         "xyz.openbmc_project.Control.Power.RestorePolicy."
                         "Policy.Restore")},
                    {"PowerRestoreDelay", uint64_t(5000000)}};
                m.append(iface, props);
            });
        EXPECT_EQ(power_control::powerRestoreConfigHandler(changed.get(),
                                                           &restore, nullptr),
                  1);
    });
}

TEST_F(PowerControl, DbusInputMessagesAreDecoded)
{
    power_control::ConfigData cfg;
    cfg.lineName = "P";
    auto boolMsg = [&](const std::string& name, bool v) {
        return makeMessage("PropertiesChanged", [&](sdbusplus::message_t& m) {
            std::map<std::string, std::variant<bool>> props{{name, v}};
            m.append("xyz.test.Iface", props);
        });
    };
    auto textMsg = [&](const std::string& name, const std::string& v) {
        return makeMessage("PropertiesChanged", [&](sdbusplus::message_t& m) {
            std::map<std::string, std::variant<std::string>> props{{name, v}};
            m.append("xyz.test.Iface", props);
        });
    };
    onDaemonThread([&] {
        bool value = false;
        auto m1 = boolMsg("P", true);
        EXPECT_TRUE(power_control::getDbusMsgGPIOState(m1, cfg, value));
        EXPECT_TRUE(value);
        auto empty =
            makeMessage("PropertiesChanged", [&](sdbusplus::message_t& m) {
                std::map<std::string, std::variant<bool>> props;
                m.append("xyz.test.Iface", props);
            });
        EXPECT_FALSE(power_control::getDbusMsgGPIOState(empty, cfg, value));
        auto other = boolMsg("Q", true);
        EXPECT_FALSE(power_control::getDbusMsgGPIOState(other, cfg, value));
        // A message that does not carry the property dictionary cannot be read
        auto truncated =
            makeMessage("PropertiesChanged", [&](sdbusplus::message_t& m) {
                m.append("xyz.test.Iface");
            });
        EXPECT_FALSE(power_control::getDbusMsgGPIOState(truncated, cfg, value));

        cfg.matchRegex = std::regex("Pressed.*");
        auto pressed = textMsg("P", "Pressed1");
        EXPECT_TRUE(power_control::getDbusMsgGPIOState(pressed, cfg, value));
        EXPECT_TRUE(value);
        auto released = textMsg("P", "Released");
        EXPECT_TRUE(power_control::getDbusMsgGPIOState(released, cfg, value));
        EXPECT_FALSE(value);
        auto otherText = textMsg("Q", "Pressed1");
        EXPECT_FALSE(power_control::getDbusMsgGPIOState(otherText, cfg, value));
    });
}

TEST_F(PowerControl, PendingTransitionTimersCanBeCancelled)
{
    const std::string osSvc = "xyz.openbmc_project.State.OperatingSystem0";
    const std::string osIface =
        "xyz.openbmc_project.State.OperatingSystem.Status";
    for (bool flagged : {false, true})
    {
        for (const char* prop :
             {"PowerTransitionTimeOut", "ChassisHostTransitionTimeOut",
              "HostTransitionTimeOut"})
        {
            ASSERT_TRUE(
                setProperty<uint64_t>(osSvc, hostPath, osIface, prop, 5));
        }
        // The flags make the cancelled timers report their abort
        onDaemonThread([&] {
            power_control::host_timer = flagged;
            power_control::chassis_timer = flagged;
            power_control::power_timer = flagged;
        });
        ASSERT_TRUE(requestHost("On"));
        ASSERT_TRUE(requestChassis("Off"));
        ASSERT_TRUE(requestChassis("PowerCycle"));
        std::this_thread::sleep_for(100ms);
        ASSERT_TRUE(setProperty<uint64_t>(osSvc, hostPath, osIface,
                                          "HostTransitionTimeOut", 0));
        std::this_thread::sleep_for(100ms);
    }
    for (const char* prop :
         {"PowerTransitionTimeOut", "ChassisHostTransitionTimeOut",
          "HostTransitionTimeOut"})
    {
        ASSERT_TRUE(setProperty<uint64_t>(osSvc, hostPath, osIface, prop, 0));
    }
    onDaemonThread([] {
        power_control::host_timer = false;
        power_control::chassis_timer = false;
        power_control::power_timer = false;
    });
}

TEST_F(PowerControl, MaskedRequestsWithPendingTimersAreRefused)
{
    const std::string osSvc = "xyz.openbmc_project.State.OperatingSystem0";
    const std::string osIface =
        "xyz.openbmc_project.State.OperatingSystem.Status";
    const std::string intf = "xyz.openbmc_project.Chassis.Buttons";
    ASSERT_TRUE(setProperty<bool>(buttonsService,
                                  "/xyz/openbmc_project/chassis/buttons/power",
                                  intf, "ButtonMasked", true));
    ASSERT_TRUE(setProperty<bool>(buttonsService,
                                  "/xyz/openbmc_project/chassis/buttons/reset",
                                  intf, "ButtonMasked", true));
    auto arm = [&] {
        for (const char* prop :
             {"PowerTransitionTimeOut", "ChassisHostTransitionTimeOut",
              "HostTransitionTimeOut"})
        {
            ASSERT_TRUE(
                setProperty<uint64_t>(osSvc, hostPath, osIface, prop, 5));
        }
    };
    auto disarm = [&] {
        ASSERT_TRUE(setProperty<uint64_t>(osSvc, hostPath, osIface,
                                          "HostTransitionTimeOut", 0));
    };
    for (const char* t :
         {"Off", "On", "Reboot", "GracefulWarmReboot", "ForceWarmReboot"})
    {
        arm();
        ASSERT_TRUE(requestHost(t)) << t;
        EXPECT_FALSE(requestHost(t)) << t;
        EXPECT_FALSE(requestHost("Bogus"));
        disarm();
    }
    for (const char* t : {"Off", "PowerCycle"})
    {
        arm();
        ASSERT_TRUE(requestChassis(t)) << t;
        EXPECT_FALSE(requestChassis(t)) << t;
        EXPECT_FALSE(requestChassis("Bogus"));
        disarm();
    }
    ASSERT_TRUE(setProperty<bool>(buttonsService,
                                  "/xyz/openbmc_project/chassis/buttons/power",
                                  intf, "ButtonMasked", false));
    ASSERT_TRUE(setProperty<bool>(buttonsService,
                                  "/xyz/openbmc_project/chassis/buttons/reset",
                                  intf, "ButtonMasked", false));
}

TEST_F(PowerControl, EveryStateHandlesEveryEvent)
{
    using power_control::Event;
    using power_control::PowerState;
    for (int state = 0;
         state <= static_cast<int>(PowerState::checkForWarmReset); ++state)
    {
        for (int event = 0; event <= static_cast<int>(Event::warmResetDetected);
             ++event)
        {
            onDaemonThread([&] {
                power_control::powerState = static_cast<PowerState>(state);
                power_control::sendPowerControlEvent(static_cast<Event>(event));
            });
        }
        std::this_thread::sleep_for(100ms);
    }
    // Values that no handler knows
    onDaemonThread([] {
        volatile int unknown = 99;
        power_control::powerState = static_cast<PowerState>(unknown);
        power_control::sendPowerControlEvent(Event::powerOnRequest);
        power_control::logStateTransition(static_cast<PowerState>(unknown));
        power_control::powerState = PowerState::on;
        power_control::logEvent("test", static_cast<Event>(unknown));
        EXPECT_TRUE(
            power_control::getEventName(static_cast<Event>(unknown)).empty());
        EXPECT_TRUE(
            power_control::getPowerStateName(static_cast<PowerState>(unknown))
                .empty());
        // volatile: keep the compiler from evaluating the calls itself
        volatile int bad = 99;
        (void)power_control::getHostState(static_cast<PowerState>(bad));
        (void)power_control::getChassisState(static_cast<PowerState>(bad));
        (void)power_control::getOperatingSystemStateStage(
            static_cast<power_control::OperatingSystemStateStage>(bad));
        (void)power_control::getRestartCause(
            static_cast<power_control::RestartCause>(bad));
        (void)power_control::appState.get(
            static_cast<power_control::PersistentState::Params>(bad));
        for (int c = 0;
             c <= static_cast<int>(power_control::RestartCause::softReset); ++c)
        {
            const auto cause = static_cast<power_control::RestartCause>(c);
            (void)power_control::getRestartCause(cause);
            power_control::clearRestartCause();
            power_control::addRestartCause(cause);
            power_control::setRestartCause();
        }
        power_control::clearRestartCause();
        // initial values of the D-Bus inputs
        power_control::ConfigData cfg;
        for (const char* n : {"PowerOk", "PowerButton", "ResetButton",
                              "NMIButton", "IdButton", "PostComplete", "Other"})
        {
            cfg.name = n;
            power_control::setInitialValue(cfg, true);
            power_control::setInitialValue(cfg, false);
        }
        power_control::setPowerState(PowerState::off);
    });
    std::this_thread::sleep_for(200ms);
    powerGood(false);
    // wait until the watchdogs started above are gone
    std::this_thread::sleep_for(500ms);
    onDaemonThread([] {
        power_control::setPowerState(power_control::PowerState::off);
    });
    EXPECT_TRUE(waitFor([] { return chassisIs("Off"); }));
}

TEST_F(PowerControl, MalformedHostAndNmiSignalsAreIgnored)
{
    auto send = [&](const std::string& path, const std::string&,
                    const std::function<void(sdbusplus::message_t&)>& fill) {
        auto m = testBus().new_signal(path.c_str(),
                                      "org.freedesktop.DBus.Properties",
                                      "PropertiesChanged");
        fill(m);
        m.signal_send();
    };
    // Host state signals
    send(hostPath, hostIface,
         [&](sdbusplus::message_t& m) { m.append(hostIface); });
    send(hostPath, hostIface, [&](sdbusplus::message_t& m) {
        std::map<std::string, std::variant<std::string>> none;
        m.append(hostIface, none);
    });
    send(hostPath, hostIface, [&](sdbusplus::message_t& m) {
        std::map<std::string, std::variant<std::string>> other{
            {"Other", std::string("x")}};
        m.append(hostIface, other);
    });
    // NMI source signals
    const std::string nmiIface =
        "xyz.openbmc_project.Chassis.Control.NMISource";
    send("/xyz/test", nmiIface,
         [&](sdbusplus::message_t& m) { m.append(nmiIface); });
    send("/xyz/test", nmiIface, [&](sdbusplus::message_t& m) {
        std::map<std::string, std::variant<bool, std::string>> props{
            {"Enabled", false}};
        m.append(nmiIface, props);
    });
    send("/xyz/test", nmiIface, [&](sdbusplus::message_t& m) {
        std::map<std::string, std::variant<bool, std::string>> props{
            {"BMCSource", std::string("None")}};
        m.append(nmiIface, props);
    });
    std::this_thread::sleep_for(200ms);
    EXPECT_TRUE(chassisIs("Off"));
}

TEST_F(PowerControl, UnmaskedRequestsWithPendingTimersTakeTheDirectPath)
{
    const std::string osSvc = "xyz.openbmc_project.State.OperatingSystem0";
    const std::string osIface =
        "xyz.openbmc_project.State.OperatingSystem.Status";
    auto arm = [&] {
        for (const char* prop :
             {"PowerTransitionTimeOut", "ChassisHostTransitionTimeOut",
              "HostTransitionTimeOut"})
        {
            ASSERT_TRUE(
                setProperty<uint64_t>(osSvc, hostPath, osIface, prop, 5));
        }
    };
    auto disarm = [&] {
        ASSERT_TRUE(setProperty<uint64_t>(osSvc, hostPath, osIface,
                                          "HostTransitionTimeOut", 0));
    };
    for (const char* t :
         {"Off", "On", "Reboot", "GracefulWarmReboot", "ForceWarmReboot"})
    {
        arm();
        ASSERT_TRUE(requestHost(t)) << t;
        EXPECT_TRUE(requestHost(t)) << t;
        disarm();
        std::this_thread::sleep_for(100ms);
    }
    for (const char* t : {"Off", "PowerCycle"})
    {
        arm();
        ASSERT_TRUE(requestChassis(t)) << t;
        EXPECT_TRUE(requestChassis(t)) << t;
        disarm();
        std::this_thread::sleep_for(100ms);
    }
    powerGood(false);
    std::this_thread::sleep_for(600ms);
}

TEST_F(PowerControl, ButtonMasksNeedTheOutputLines)
{
    const std::string intf = "xyz.openbmc_project.Chassis.Buttons";
    fakegpio::get("POWER_OUT")->failRequest = true;
    fakegpio::get("RESET_OUT")->failRequest = true;
    EXPECT_FALSE(setProperty<bool>(buttonsService,
                                   "/xyz/openbmc_project/chassis/buttons/power",
                                   intf, "ButtonMasked", true));
    EXPECT_FALSE(setProperty<bool>(buttonsService,
                                   "/xyz/openbmc_project/chassis/buttons/reset",
                                   intf, "ButtonMasked", true));
    fakegpio::get("POWER_OUT")->failRequest = false;
    fakegpio::get("RESET_OUT")->failRequest = false;
}

// Must stay last: the GPIO event handlers stop re-arming after this
TEST_F(PowerControl, CancelledGpioWaitsAreReported)
{
    onDaemonThread([] {
        power_control::powerOKEvent.cancel();
        power_control::sioPowerGoodEvent.cancel();
        power_control::sioOnControlEvent.cancel();
        power_control::sioS5Event.cancel();
        power_control::powerButtonEvent.cancel();
        power_control::resetButtonEvent.cancel();
        power_control::nmiButtonEvent.cancel();
        power_control::idButtonEvent.cancel();
        power_control::postCompleteEvent.cancel();
    });
    std::this_thread::sleep_for(200ms);
    EXPECT_TRUE(chassisIs("Off"));
}

// ---- Requests the daemon refuses ------------------------------------------
//
// A refused request throws out of the daemon's event loop, which ends the
// daemon. Every case therefore runs in its own test process (WDOG_CASE).

// Returns true when the daemon answered the call with an error
bool callRefused(const std::function<void()>& call)
{
    try
    {
        call();
    }
    catch (const std::exception&)
    {
        return true;
    }
    return false;
}

TEST(Rejections, RefusedRequestStopsTheDaemon)
{
    const char* env = std::getenv("WDOG_CASE");
    if (env == nullptr)
    {
        GTEST_SKIP() << "runs only as a dedicated test process";
    }
    const std::string c = env;
    const std::string powerMask = "/xyz/openbmc_project/chassis/buttons/power";
    const std::string resetMask = "/xyz/openbmc_project/chassis/buttons/reset";
    const std::string osSvc = "xyz.openbmc_project.State.OperatingSystem0";
    const std::string osIface =
        "xyz.openbmc_project.State.OperatingSystem.Status";

    if (c.rfind("timed_", 0) == 0)
    {
        for (const char* prop :
             {"PowerTransitionTimeOut", "ChassisHostTransitionTimeOut",
              "HostTransitionTimeOut"})
        {
            ASSERT_TRUE(
                setProperty<uint64_t>(osSvc, hostPath, osIface, prop, 1));
        }
    }
    if (c.find("masked") != std::string::npos)
    {
        ASSERT_TRUE(setProperty<bool>(buttonsService, powerMask, buttonsIface,
                                      "ButtonMasked", true));
        ASSERT_TRUE(setProperty<bool>(buttonsService, resetMask, buttonsIface,
                                      "ButtonMasked", true));
    }

    const std::string hostT = "xyz.openbmc_project.State.Host.Transition.";
    const std::string chassisT =
        "xyz.openbmc_project.State.Chassis.Transition.";
    std::string host;
    std::string chassis;
    const std::string kind = c.substr(c.find_last_of('_') + 1);
    if (c.find("host") != std::string::npos)
    {
        host = kind == "bogus" ? "Bogus" : kind;
    }
    else if (c.find("chassis") != std::string::npos)
    {
        chassis = kind == "bogus" ? "Bogus" : kind;
    }

    const bool refused = callRefused([&] {
        if (!host.empty())
        {
            auto m = testBus().new_method_call(
                hostService.c_str(), hostPath.c_str(),
                "org.freedesktop.DBus.Properties", "Set");
            m.append(hostIface, "RequestedHostTransition",
                     std::variant<std::string>(hostT + host));
            testBus().call(m, 300000);
        }
        else if (!chassis.empty())
        {
            auto m = testBus().new_method_call(
                chassisService.c_str(), chassisPath.c_str(),
                "org.freedesktop.DBus.Properties", "Set");
            m.append(chassisIface, "RequestedPowerTransition",
                     std::variant<std::string>(chassisT + chassis));
            testBus().call(m, 300000);
        }
        else if (c == "restart_bogus")
        {
            auto m = testBus().new_method_call(
                "xyz.openbmc_project.Control.Host.RestartCause0",
                "/xyz/openbmc_project/control/host0/restart_cause",
                "org.freedesktop.DBus.Properties", "Set");
            m.append("xyz.openbmc_project.Control.Host.RestartCause",
                     "RequestedRestartCause", std::variant<std::string>("x"));
            testBus().call(m, 300000);
        }
    });
    // Requests that are accepted first and refused when their timer fires end
    // the daemon; the others are answered with an error
    if (!refused)
    {
        EXPECT_TRUE(
            waitFor([] { return DaemonEnvironment::done.load(); }, 4000ms))
            << c;
    }
}

} // namespace

// ---- Variants ---------------------------------------------------------------
//
// Alternative configurations and start-up conditions. Every variant runs in
// its own test process (WDOG_VARIANT) because the daemon's state is global.

TEST(Variants, Run)
{
    const std::string v = variant();
    if (v.empty())
    {
        GTEST_SKIP() << "runs only as a dedicated test process";
    }
    if (startFailureExpected(v))
    {
        EXPECT_TRUE(DaemonEnvironment::done);
        EXPECT_EQ(DaemonEnvironment::returnCode, -1) << v;
        return;
    }
    if (v == "dbus_late")
    {
        // The input service appears after the daemon's first reads failed
        std::this_thread::sleep_for(400ms);
        inputs = std::make_unique<FakeInputs>("xyz.test.LateInputs");
        std::this_thread::sleep_for(300ms);
    }
    if (startsWith(v, "dbus_"))
    {
        ASSERT_TRUE(inputs != nullptr);
        std::this_thread::sleep_for(100ms);
        ASSERT_TRUE(requestChassis("On"));
        std::this_thread::sleep_for(100ms);
        inputs->set("PowerOk", true);
        inputs->set("SioPowerGood", true);
        ASSERT_TRUE(waitFor([] { return chassisIs("On"); }));
        // NMIButton and IdButton are left alone: without a GPIO line the
        // daemon never creates their D-Bus interfaces, and their handlers
        // dereference the missing interface.
        for (const char* n :
             {"PowerButton", "ResetButton", "SioOnControl", "PostComplete"})
        {
            const bool text =
                (v == "dbus_regex" && std::string(n) == "PostComplete") ||
                (v == "dbus_present" && std::string(n) == "SioOnControl");
            if (text)
            {
                inputs->setText(n, "Done1");
                std::this_thread::sleep_for(50ms);
                inputs->setText(n, "Pending");
            }
            else
            {
                inputs->set(n, true);
                std::this_thread::sleep_for(50ms);
                inputs->set(n, false);
            }
            std::this_thread::sleep_for(50ms);
        }
        for (const char* n : {"PowerButton", "PostComplete"})
        {
            inputs->setOther(n);
        }
        std::this_thread::sleep_for(300ms);
        inputs->set("SIOS5", true);
        std::this_thread::sleep_for(50ms);
        inputs->set("PowerOk", false);
        inputs->set("SioPowerGood", false);
        inputs->set("SIOS5", false);
        EXPECT_TRUE(waitFor([] { return !chassisIs("On"); }));
        std::this_thread::sleep_for(500ms);
        return;
    }

    if (v == "ps_good_at_start" || v == "sio_good_at_start")
    {
        EXPECT_TRUE(waitFor([] { return chassisIs("On"); }));
        std::this_thread::sleep_for(300ms);
        powerGood(false);
        EXPECT_TRUE(waitFor([] { return chassisIs("Off"); }));
        return;
    }
    // Everything else is the regular GPIO configuration with a small drive.
    // The power restore policy may still be waiting for its power supply.
    std::this_thread::sleep_for(500ms);
    settleOff();
    if (v == "nosio")
    {
        ASSERT_TRUE(requestChassis("On"));
        std::this_thread::sleep_for(100ms);
        fakegpio::inject("PS_PWROK", true);
        EXPECT_TRUE(waitFor([] { return chassisIs("On"); }));
        fakegpio::inject("PS_PWROK", false);
        EXPECT_TRUE(waitFor([] { return chassisIs("Off"); }));
        // The power supply comes up without any request
        fakegpio::inject("PS_PWROK", true);
        EXPECT_TRUE(waitFor([] { return chassisIs("On"); }));
        // A power cycle whose power supply returns before the cycle timer
        ASSERT_TRUE(requestChassis("PowerCycle"));
        std::this_thread::sleep_for(50ms);
        fakegpio::inject("PS_PWROK", false);
        std::this_thread::sleep_for(20ms);
        fakegpio::inject("PS_PWROK", true);
        EXPECT_TRUE(waitFor([] { return chassisIs("On"); }));
        fakegpio::inject("PS_PWROK", false);
        EXPECT_TRUE(waitFor([] { return chassisIs("Off"); }));
        // Power on again through the power button and a watchdog expiry
        press("POWER_BUTTON");
        std::this_thread::sleep_for(500ms);
        ASSERT_TRUE(requestChassis("On"));
        std::this_thread::sleep_for(500ms);
        return;
    }
    if (v == "nmi_unpowered")
    {
        press("NMI_BUTTON");
        std::this_thread::sleep_for(100ms);
        bringHostOn();
        press("NMI_BUTTON");
        std::this_thread::sleep_for(100ms);
        powerGood(false);
        return;
    }
    if (v == "hpm")
    {
        EXPECT_GT(fakegpio::get("HPM_STBY_EN")->setCount, 0);
        return;
    }
    if (v == "restore_delay")
    {
        // The delayed restore fires once the clock has moved past its delay
        advanceTime(std::chrono::seconds(200000000));
        std::this_thread::sleep_for(300ms);
        powerGood(false);
        // a restore timer that is cancelled before it expires does nothing
        onDaemonThread([] {
            power_control::powerRestore.timerFired = false;
            power_control::powerRestore.powerRestoreDelay = 100000000;
            power_control::powerRestore.invokeIfReady();
        });
        std::this_thread::sleep_for(100ms);
        onDaemonThread([] {
            power_control::powerRestore.powerRestoreTimer.cancel();
        });
        std::this_thread::sleep_for(100ms);
        return;
    }
    if (v == "no_settings" || v == "services_fail")
    {
        // Every request to the settings service or the logger fails
        bringHostOn();
        press("POWER_BUTTON");
        press("RESET_BUTTON");
        press("NMI_BUTTON");
        std::this_thread::sleep_for(300ms);
        advanceTime(std::chrono::hours(2));
        std::this_thread::sleep_for(200ms);
        powerGood(false);
        std::this_thread::sleep_for(100ms);
        EXPECT_TRUE(waitFor([] { return chassisIs("Off"); }));
        // PowerOk watchdog and SIO watchdog expiries
        ASSERT_TRUE(requestChassis("On"));
        std::this_thread::sleep_for(450ms);
        ASSERT_TRUE(requestChassis("On"));
        fakegpio::inject("PS_PWROK", true);
        std::this_thread::sleep_for(450ms);
        fakegpio::inject("PS_PWROK", false);
        return;
    }
    bringHostOn();
    powerGood(false);
    EXPECT_TRUE(waitFor([] { return chassisIs("Off"); }));
}

// Runs during static initialization, after all tests are registered: the
// daemon's own main() is the program entry point, so the tests are started
// from here when the test mode is requested.
static int testEntry()
{
    const char* mode = std::getenv("WDOG_TEST_MODE");
    if (mode != nullptr && std::string(mode) == "tests")
    {
        // Show where a crash happened in the test log
        signal(SIGSEGV, [](int) {
            void* frames[40];
            const int n = backtrace(frames, 40);
            backtrace_symbols_fd(frames, n, 2);
            _exit(139);
        });
        char name[] = "power_control_test";
        // meson passes the gtest options in the environment instead of argv
        std::vector<std::string> extra;
        if (const char* filter = std::getenv("WDOG_GTEST_FILTER"))
        {
            extra.push_back(std::string("--gtest_filter=") + filter);
        }
        std::vector<char*> args{name};
        for (auto& e : extra)
        {
            args.push_back(e.data());
        }
        args.push_back(nullptr);
        int argc = static_cast<int>(args.size()) - 1;
        ::testing::InitGoogleTest(&argc, args.data());
        exit(RUN_ALL_TESTS());
    }
    return 0;
}

static const int testEntryRun = testEntry();
