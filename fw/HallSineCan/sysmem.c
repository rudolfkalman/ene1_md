#include <errno.h>
#include <stddef.h>
#include <stdint.h>

extern char _end;
extern char _sstack;

/* newlib-nano's integer formatter may request heap storage. Keep the heap
 * below the linker's reserved stack region; never grow into the motor ISR stack. */
void *_sbrk(ptrdiff_t increment)
{
    static uintptr_t cursor;
    if (cursor == 0U) cursor = ((uintptr_t)&_end + 7U) & ~(uintptr_t)7U;
    if (increment < 0 || cursor > (uintptr_t)&_sstack ||
        (uintptr_t)increment > UINTPTR_MAX - cursor) {
        errno = ENOMEM;
        return (void *)-1;
    }
    uintptr_t next = (cursor + (uintptr_t)increment + 7U) & ~(uintptr_t)7U;
    if (next > (uintptr_t)&_sstack) {
        errno = ENOMEM;
        return (void *)-1;
    }
    void *previous = (void *)cursor;
    cursor = next;
    return previous;
}
