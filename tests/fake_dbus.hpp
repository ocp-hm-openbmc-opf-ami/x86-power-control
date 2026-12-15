// SPDX-License-Identifier: Apache-2.0
//
// Starts a private dbus-daemon and points the default bus environment at it.
#pragma once

#include <sys/prctl.h>
#include <sys/types.h>
#include <sys/wait.h>
#include <unistd.h>

#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <string>

namespace fakedbus
{

// Starts a private dbus-daemon and points the default bus env vars at it.
// Returns the daemon pid, or 0 on failure. The daemon is killed by the kernel
// if this process dies (PR_SET_PDEATHSIG), so a crashing test cannot leak it.
inline int startDaemon()
{
    char cfg[] = "/tmp/fakedbusXXXXXX";
    int fd = mkstemp(cfg);
    if (fd < 0)
    {
        return 0;
    }
    close(fd);
    {
        std::ofstream f(cfg);
        f << "<busconfig><type>session</type>"
             "<listen>unix:tmpdir=/tmp</listen><auth>EXTERNAL</auth>"
             "<policy context=\"default\"><allow send_destination=\"*\" "
             "eavesdrop=\"true\"/><allow eavesdrop=\"true\"/>"
             "<allow own=\"*\"/>";
        if (const char* deny = std::getenv("WDOG_DENY_NAME"))
        {
            f << "<deny own=\"" << deny << "\"/>";
        }
        f << "</policy></busconfig>";
    }
    int fds[2];
    if (pipe(fds) != 0)
    {
        std::remove(cfg);
        return 0;
    }
    const pid_t parent = getpid();
    pid_t child = fork();
    if (child < 0)
    {
        std::remove(cfg);
        return 0;
    }
    if (child == 0)
    {
        prctl(PR_SET_PDEATHSIG, SIGKILL);
        if (getppid() != parent)
        {
            _exit(1);
        }
        dup2(fds[1], STDOUT_FILENO);
        close(fds[0]);
        close(fds[1]);
        std::string arg = std::string("--config-file=") + cfg;
        execlp("dbus-daemon", "dbus-daemon", arg.c_str(), "--nofork",
               "--print-address", static_cast<char*>(nullptr));
        _exit(1);
    }
    close(fds[1]);
    char addr[512] = {};
    ssize_t n = 0;
    size_t len = 0;
    while (len < sizeof(addr) - 1 && (n = read(fds[0], addr + len, 1)) == 1 &&
           addr[len] != '\n')
    {
        ++len;
    }
    close(fds[0]);
    std::remove(cfg);
    if (len == 0)
    {
        kill(child, SIGKILL);
        waitpid(child, nullptr, 0);
        return 0;
    }
    addr[len] = '\0';
    setenv("DBUS_SESSION_BUS_ADDRESS", addr, 1);
    setenv("DBUS_SYSTEM_BUS_ADDRESS", addr, 1);
    setenv("DBUS_STARTER_BUS_TYPE", "session", 1);
    return child;
}

} // namespace fakedbus
