/* D0 bring-up: prove the qcc cross-compiler and the QNX target work. */
#include <stdio.h>
#include <sys/utsname.h>

int main(void)
{
    struct utsname u;
    if (uname(&u) == 0) {
        printf("PRUDENCE hello from %s %s (%s)\n", u.sysname, u.release, u.machine);
    } else {
        printf("PRUDENCE hello\n");
    }
    return 0;
}
