add_rules("mode.debug", "mode.release")
set_defaultmode("release")
set_toolchains("clang")

option("type")
set_default("bubin")
set_showmenu(true)
set_description("指定要编译的机器人类型")
set_values("infantry", "hero", "sentry", "bubin")
after_check(function(option)
	option:add("defines", "CONFIG_" .. string.upper(option:value()))
	option:set("basename", option:value())
end)

option_end()

local robot = get_config("type") or "bubin"
if robot ~= "bubin" then
    add_requires("serial")
end

target("GKDControl")
set_kind("binary")
set_languages("c++23")
add_files("src/*.cc", "src/**/*.cc")
add_includedirs(
	"include",
	"include/chassis",
	"include/configs",
	"include/device",
	"include/device/referee",
	"include/gimbal",
	"include/utils",
	"include/logger",
	"./include/control",
	"./include/robot_controller",
	"./include/io",
	"./include/shoot"
)
if robot == "bubin" then
    -- Use the tracked Linux serial implementation, including on an offline NUC.
    add_includedirs("3rdparty/include")
    add_files("3rdparty/src-serial/src/serial.cc",
              "3rdparty/src-serial/src/impl/unix.cc",
              "3rdparty/src-serial/src/impl/list_ports/list_ports_linux.cc")
    add_syslinks("pthread")
else
    add_packages("serial")
end
set_warnings("allextra")

add_options("type")
set_basename(robot)

if is_mode("debug") then
	add_defines("__DEBUG__")
end
