#ifndef __CONFIG_TYPE__
#define __CONFIG_TYPE__
// clang-format off
#include "macro_helpers.hpp"
#include MUXDEF(CONFIG_SENTRY, "config_sentry.hpp", MUXDEF(CONFIG_HERO, "config_hero.hpp", MUXDEF(CONFIG_INFANTRY, "config_infantry.hpp", MUXDEF(CONFIG_INFANTRY_TUNNEL, "config_infantry_tunnel.hpp", "config_fallback.hpp"))))
// clang-format on
#endif
