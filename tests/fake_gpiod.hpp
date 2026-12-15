// SPDX-License-Identifier: Apache-2.0
//
// A software GPIO controller that replaces the libgpiod C++ line API for the
// test executable. Lines are looked up by name, output writes are recorded and
// input edges can be injected by the tests.
#pragma once

#include <sys/eventfd.h>
#include <unistd.h>

#include <atomic>
#include <bitset>
#include <chrono>
#include <cstdint>
#include <deque>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <set>
#include <stdexcept>
#include <string>
#include <system_error>
#include <vector>

// The line class keeps its state in private members that the fake has to set
#define private public
#include <gpiod.hpp>
#undef private

namespace fakegpio
{

struct FakeLine
{
    std::string name;
    std::atomic<int> value{0};
    std::atomic<bool> requested{false};
    std::atomic<int> setCount{0};
    int eventFd = -1;
    std::mutex mutex;
    std::deque<int> events;
    // Called (on the daemon thread) after every set_value()
    std::function<void(FakeLine&, int)> onSet;
    // When true request() throws
    std::atomic<bool> failRequest{false};
    // When true event_get_fd() reports an error
    std::atomic<bool> badFd{false};
    // When true find_line() throws
    std::atomic<bool> throwFind{false};
    std::vector<int> history;
};

inline std::mutex& worldMutex()
{
    static std::mutex m;
    return m;
}

inline std::map<std::string, std::unique_ptr<FakeLine>>& lines()
{
    static std::map<std::string, std::unique_ptr<FakeLine>> l;
    return l;
}

inline FakeLine& add(const std::string& name, int initial = 0)
{
    std::lock_guard<std::mutex> lock(worldMutex());
    auto& slot = lines()[name];
    slot = std::make_unique<FakeLine>();
    slot->name = name;
    slot->value = initial;
    return *slot;
}

inline FakeLine* get(const std::string& name)
{
    std::lock_guard<std::mutex> lock(worldMutex());
    auto it = lines().find(name);
    return it == lines().end() ? nullptr : it->second.get();
}

// Changes an input line and queues the matching edge event
inline void inject(const std::string& name, bool rising)
{
    FakeLine* line = get(name);
    if (line == nullptr)
    {
        throw std::runtime_error("no such fake line " + name);
    }
    {
        std::lock_guard<std::mutex> lock(line->mutex);
        line->value = rising ? 1 : 0;
        line->events.push_back(rising ? 1 : 0);
    }
    if (line->eventFd >= 0)
    {
        uint64_t one = 1;
        (void)!write(line->eventFd, &one, sizeof(one));
    }
}

inline FakeLine* from(const gpiod::line& l)
{
    return reinterpret_cast<FakeLine*>(l._m_line);
}

} // namespace fakegpio

namespace gpiod
{

line::line() : _m_line(nullptr), _m_chip() {}

line find_line(const ::std::string& name)
{
    line result;
    auto* fake = fakegpio::get(name);
    if (fake != nullptr && fake->throwFind)
    {
        throw ::std::runtime_error("fake find failure");
    }
    result._m_line = reinterpret_cast<::gpiod_line*>(fake);
    return result;
}

void line::request(const line_request& config, int default_val) const
{
    auto* fake = fakegpio::from(*this);
    if (fake == nullptr || fake->failRequest)
    {
        throw ::std::system_error(EBUSY, ::std::generic_category(),
                                  "fake request failure");
    }
    fake->requested = true;
    if (config.request_type == line_request::DIRECTION_OUTPUT)
    {
        fake->value = default_val;
        fake->history.push_back(default_val);
        ++fake->setCount;
        if (fake->onSet)
        {
            fake->onSet(*fake, default_val);
        }
    }
    else if (fake->eventFd < 0)
    {
        fake->eventFd = eventfd(0, EFD_NONBLOCK | EFD_SEMAPHORE);
    }
}

int line::get_value() const
{
    auto* fake = fakegpio::from(*this);
    if (fake == nullptr)
    {
        throw ::std::system_error(EINVAL, ::std::generic_category(),
                                  "null line");
    }
    return fake->value;
}

void line::set_value(int val) const
{
    auto* fake = fakegpio::from(*this);
    if (fake == nullptr)
    {
        throw ::std::system_error(EINVAL, ::std::generic_category(),
                                  "null line");
    }
    fake->value = val;
    fake->history.push_back(val);
    ++fake->setCount;
    if (fake->onSet)
    {
        fake->onSet(*fake, val);
    }
}

int line::event_get_fd() const
{
    auto* fake = fakegpio::from(*this);
    return (fake == nullptr || fake->badFd) ? -1 : fake->eventFd;
}

line_event line::event_read() const
{
    auto* fake = fakegpio::from(*this);
    line_event ev{};
    uint64_t counter = 0;
    if (fake == nullptr || fake->eventFd < 0 ||
        read(fake->eventFd, &counter, sizeof(counter)) < 0)
    {
        throw ::std::system_error(EAGAIN, ::std::generic_category(),
                                  "no event");
    }
    int type = 0;
    {
        ::std::lock_guard<::std::mutex> lock(fake->mutex);
        type = fake->events.front();
        fake->events.pop_front();
    }
    ev.event_type = type ? line_event::RISING_EDGE : line_event::FALLING_EDGE;
    ev.source = *this;
    return ev;
}

void line::reset()
{
    _m_line = nullptr;
}

bool line::operator==(const line& rhs) const noexcept
{
    return _m_line == rhs._m_line;
}

bool line::operator!=(const line& rhs) const noexcept
{
    return _m_line != rhs._m_line;
}

line::operator bool() const noexcept
{
    return _m_line != nullptr;
}

bool line::operator!() const noexcept
{
    return _m_line == nullptr;
}

} // namespace gpiod
