/* D0 bring-up: TCP echo server. Proves that the Windows simulator can reach
 * a process on the QNX target through the QEMU port forward.
 * Usage: echo_server [port]   (default 5555)
 */
#include <arpa/inet.h>
#include <netinet/in.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <unistd.h>

int main(int argc, char **argv)
{
    int port = (argc > 1) ? atoi(argv[1]) : 5555;
    int srv = socket(AF_INET, SOCK_STREAM, 0);
    if (srv < 0) { perror("socket"); return 1; }

    int one = 1;
    setsockopt(srv, SOL_SOCKET, SO_REUSEADDR, &one, sizeof one);

    struct sockaddr_in addr;
    memset(&addr, 0, sizeof addr);
    addr.sin_family = AF_INET;
    addr.sin_addr.s_addr = htonl(INADDR_ANY);
    addr.sin_port = htons((unsigned short)port);

    if (bind(srv, (struct sockaddr *)&addr, sizeof addr) < 0) { perror("bind"); return 1; }
    if (listen(srv, 4) < 0) { perror("listen"); return 1; }
    printf("echo_server listening on port %d\n", port);
    fflush(stdout);

    for (;;) {
        struct sockaddr_in peer;
        socklen_t plen = sizeof peer;
        int c = accept(srv, (struct sockaddr *)&peer, &plen);
        if (c < 0) { perror("accept"); continue; }
        printf("client %s:%d connected\n", inet_ntoa(peer.sin_addr), ntohs(peer.sin_port));
        fflush(stdout);

        char buf[1024];
        ssize_t n;
        while ((n = recv(c, buf, sizeof buf, 0)) > 0) {
            if (send(c, buf, (size_t)n, 0) != n) { perror("send"); break; }
        }
        close(c);
        printf("client disconnected\n");
        fflush(stdout);
    }
}
