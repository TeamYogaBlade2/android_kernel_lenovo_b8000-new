/* B8000: 3.4 内核跑 4.4 binder 驱动的兼容层 */
#ifndef B8000_BINDER_COMPAT_H
#define B8000_BINDER_COMPAT_H

#include <linux/sched.h>
#include <linux/syscalls.h>
#include <linux/cred.h>
#include <linux/limits.h>

/* ---- 基础原语 ---- */
#ifndef WRITE_ONCE
#define WRITE_ONCE(x, val) do { ACCESS_ONCE(x) = (val); } while (0)
#endif
#ifndef READ_ONCE
#define READ_ONCE(x) ACCESS_ONCE(x)
#endif
#ifndef PAGE_ALIGNED
#define PAGE_ALIGNED(addr) IS_ALIGNED((unsigned long)(addr), PAGE_SIZE)
#endif
#ifndef SIZE_MAX
#define SIZE_MAX ((size_t)-1)
#endif

/* ---- kuid_t (3.5+)，3.4 用 uid_t ---- */
typedef uid_t kuid_t;
#define uid_valid(uid) ((uid) != (uid_t)-1)
#define uid_eq(a, b) ((a) == (b))
#define from_kuid(ns, kuid) (kuid)
#define from_kgid(ns, kgid) (kgid)
#undef current_euid
#define current_euid() (current->cred->euid)

/* ---- 3.5+ 的 fd 表内部接口，3.4 只有 alloc_fd/fd_install/sys_close ---- */
#define __alloc_fd(files, start, end, flags) alloc_fd(start, flags)
#define __fd_install(files, fd, file) fd_install(fd, file)
#define __close_fd(files, fd) sys_close(fd)

/* ---- 3.4 的 hlist_for_each_entry 是 4 参数宏，这里换成现代 3 参数版 ---- */
#define binder_hlist_entry_safe(ptr, type, member)			\
	({ typeof(ptr) ____ptr = (ptr);					\
	   ____ptr ? hlist_entry(____ptr, type, member) : NULL; })

#undef hlist_for_each_entry
#define hlist_for_each_entry(pos, head, member)					\
	for (pos = binder_hlist_entry_safe((head)->first, typeof(*(pos)), member);\
	     pos;								\
	     pos = binder_hlist_entry_safe((pos)->member.next, typeof(*(pos)), member))

#ifndef INVALID_UID
#define INVALID_UID ((uid_t)-1)
#endif

#undef hlist_for_each_entry_safe
#define hlist_for_each_entry_safe(pos, n, head, member)				\
	for (pos = binder_hlist_entry_safe((head)->first, typeof(*(pos)), member);\
	     pos && ({ n = (pos)->member.next; 1; });				\
	     pos = binder_hlist_entry_safe(n, typeof(*(pos)), member))

#ifndef list_first_entry_or_null
#define list_first_entry_or_null(ptr, type, member) \
	(!list_empty(ptr) ? list_first_entry(ptr, type, member) : NULL)
#endif

/* ---- 优先级常量/辅助（3.4 sched.h 没有） ---- */
#ifndef MIN_NICE
#define MIN_NICE (-20)
#endif
#ifndef MAX_NICE
#define MAX_NICE 19
#endif
#ifndef NICE_TO_PRIO
#define NICE_TO_PRIO(nice) ((nice) + DEFAULT_PRIO)
#endif
#ifndef PRIO_TO_NICE
#define PRIO_TO_NICE(prio) ((prio) - DEFAULT_PRIO)
#endif
#ifndef rlimit_to_nice
#define rlimit_to_nice(rl) (MAX_NICE - (rl))
#endif

#endif /* B8000_BINDER_COMPAT_H */
