#pragma once
// Forced only for the two managed C++ components. Redirect allocations at
// their call sites without patching either package or replacing libc/IDF
// heap entry points for unrelated tasks. All blocks use the IDF heap ABI.
// Do not pre-include SDK configuration here. Upstream uses per-source
// conditional compilation in dl_tool_cache.hpp before its other includes.
#include <stddef.h>
#include <stdint.h>
extern "C" {
void* malloc(size_t) asm("arm_face_malloc");
void* calloc(size_t, size_t) asm("arm_face_calloc");
void* heap_caps_malloc(size_t, uint32_t) asm("arm_face_caps_malloc");
void* heap_caps_aligned_alloc(size_t, size_t, uint32_t) asm("arm_face_aligned");
void* heap_caps_aligned_calloc(size_t, size_t, size_t, uint32_t) asm("arm_face_aligned_zero");
}
