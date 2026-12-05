/* 仅CPU测试链接所需，不进入正常固件。 */
#include <stddef.h>
#include <sys/stat.h>
#include <errno.h>
void *_sbrk(ptrdiff_t increment) {
    static char heap[32768]; static ptrdiff_t used;
    if (increment < -used || increment > (ptrdiff_t)sizeof(heap)-used) {
        errno=ENOMEM; return (void *)-1;
    }
    void *old=heap+used; used+=increment; return old;
}
int _close(int fd) { (void)fd; return -1; }
int _fstat(int fd,struct stat *s) { (void)fd; s->st_mode=S_IFCHR; return 0; }
int _isatty(int fd) { (void)fd; return 1; }
int _lseek(int fd,int offset,int dir) { (void)fd; (void)offset; (void)dir; return 0; }
int _read(int fd,char *p,int n) { (void)fd; (void)p; (void)n; return 0; }
int _write(int fd,const char *p,int n) { (void)fd; (void)p; return n; }
int _getpid(void) { return 1; }
int _kill(int pid,int signal) { (void)pid; (void)signal; errno=EINVAL; return -1; }
