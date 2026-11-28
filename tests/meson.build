gtest_dep = dependency('gtest', main: false, required: false)
gmock_dep = dependency('gmock', required: false)

if not gtest_dep.found() or not gmock_dep.found()
    cmake = import('cmake')
    opt_var = cmake.subproject_options()
    opt_var.add_cmake_defines({'CMAKE_CXX_FLAGS': '-Wno-pedantic'})
    opt_var.set_override_option('warning_level', '3')
    opt_var.set_override_option('werror', 'true')

    gtest_proj = cmake.subproject('gtest', options: opt_var, required: true)
    if gtest_proj.found()
        gtest_dep = declare_dependency(
            dependencies: [dependency('threads'), gtest_proj.dependency('gtest')]
        )
        gmock_dep = gtest_proj.dependency('gmock')
    else
        assert(
            not get_option('tests').enabled(),
            'Googletest is required if tests are enabled',
        )
    endif
endif

# The tests include the daemon source so that its static functions can be
# reached; the daemon's main() is run from a thread.
power_control_test = executable(
    'power_control_test',
    'power_control_test.cpp',
    include_directories: include_directories('../src'),
    cpp_args: cpp_args,
    implicit_include_directories: false,
    dependencies: [deps, pdkhook_deps, gtest_dep, gmock_dep],
)
test(
    'power_control_test',
    power_control_test,
    timeout: 600,
    env: {
        'WDOG_TEST_MODE': 'tests',
        'WDOG_GTEST_FILTER': '-Rejections.*:-Variants.*',
    },
)

# Refused requests end the daemon, so every case needs its own process
rejection_cases = [
    'host_bogus',
    'chassis_bogus',
    'restart_bogus',
    'host_masked_Off',
    'host_masked_On',
    'host_masked_Reboot',
    'host_masked_GracefulWarmReboot',
    'host_masked_ForceWarmReboot',
    'chassis_masked_Off',
    'chassis_masked_On',
    'chassis_masked_PowerCycle',
    'timed_host_bogus',
    'timed_host_masked_Off',
    'timed_host_masked_On',
    'timed_host_masked_Reboot',
    'timed_host_masked_GracefulWarmReboot',
    'timed_host_masked_ForceWarmReboot',
    'timed_chassis_masked_Off',
    'timed_chassis_masked_PowerCycle',
    'timed_chassis_bogus',
]
foreach c : rejection_cases
    test(
        'power_control_reject_' + c,
        power_control_test,
        timeout: 60,
        env: {
            'WDOG_TEST_MODE': 'tests',
            'WDOG_GTEST_FILTER': 'Rejections.*',
            'WDOG_CASE': c,
        },
    )
endforeach

variants = [
    'cfg_missing_file',
    'cfg_bad_json',
    'cfg_no_powerout',
    'cfg_no_resetout',
    'cfg_no_name',
    'cfg_unknown_name',
    'cfg_no_type',
    'cfg_bad_type',
    'cfg_no_linename',
    'cfg_no_polarity',
    'cfg_bad_polarity',
    'cfg_dbus_missing_field',
    'cfg_bad_regex',
    'fail_PS_PWROK',
    'fail_SIO_POWER_GOOD',
    'fail_SIO_ONCONTROL',
    'fail_SIO_S5',
    'fail_POWER_BUTTON',
    'fail_RESET_BUTTON',
    'fail_NMI_BUTTON',
    'fail_ID_BUTTON',
    'fail_POST_COMPLETE',
    'fail_NMI_OUT',
    'fail_POWER_OUT',
    'fail_RESET_OUT',
    'fail_fd_PS_PWROK',
    'fail_fd_SIO_POWER_GOOD',
    'fail_fd_SIO_ONCONTROL',
    'fail_fd_SIO_S5',
    'fail_fd_POWER_BUTTON',
    'fail_fd_RESET_BUTTON',
    'fail_fd_POST_COMPLETE',
    'missing_PS_PWROK',
    'missing_SIO_POWER_GOOD',
    'missing_SIO_ONCONTROL',
    'missing_SIO_S5',
    'missing_POWER_BUTTON',
    'missing_RESET_BUTTON',
    'missing_POST_COMPLETE',
    'missing_NMI_OUT',
    'missing_POWER_OUT',
    'missing_RESET_OUT',
    'missing_NMI_BUTTON',
    'missing_ID_BUTTON',
    'fail_HPM_STBY_EN',
    'hpm',
    'nosio',
    'nmi_unpowered',
    'no_event_configs',
    'restore_alwayson',
    'restore_none',
    'restore_norestore',
    'restore_delay',
    'no_aclost',
    'state_missing',
    'state_bad',
    'no_settings',
    'services_fail',
    'state_dir',
    'bad_bus',
    'throw_PS_PWROK',
    'throw_SIO_POWER_GOOD',
    'throw_SIO_ONCONTROL',
    'throw_SIO_S5',
    'throw_POWER_BUTTON',
    'throw_RESET_BUTTON',
    'throw_NMI_BUTTON',
    'throw_ID_BUTTON',
    'throw_POST_COMPLETE',
    'state_dir_fail',
    'name_denied_0',
    'name_denied_1',
    'ps_good_at_start',
    'sio_good_at_start',
    'dbus_present',
    'dbus_regex',
    'dbus_late',
]
foreach v : variants
    test(
        'power_control_variant_' + v,
        power_control_test,
        timeout: 60,
        env: {
            'WDOG_TEST_MODE': 'tests',
            'WDOG_GTEST_FILTER': 'Variants.*',
            'WDOG_VARIANT': v,
        },
    )
endforeach
