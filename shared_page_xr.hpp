#pragma once

// clang-format off
/* === MODULE MANIFEST V2 ===
module_description: 共享页 ABI 与跨核命令通道（纯头文件库）/ Shared-page ABI and cross-core command channel (header-only library)
depends: []
# 纯库模块：没有实例类，CI 只编译一个 #include，不探测构造函数。
# Source-only library module: the CI probe compiles a single #include.
standalone: false
=== END MANIFEST === */
// clang-format on

// 模块的公开入口：任何依赖它的模块 #include 这一行即可拿到全部公开头文件。
// Public entry point: a dependent module includes this single header.
#include "command_channel.hpp"
#include "console_page.hpp"
#include "linux_mapping.hpp"
#include "mailbox.hpp"
#include "page_view.hpp"
#include "shared_page.hpp"
