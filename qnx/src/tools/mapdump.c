/*
 * mapdump: print the QNX elevation map around a point (debug tool).
 * Usage: mapdump x y [radius_m]
 * One character per cell, north up: '.' free, '#' obstacle, '^' steep,
 * ' ' unknown, '@' the requested point.
 */
#include <fcntl.h>
#include <stdio.h>
#include <stdlib.h>
#include <sys/mman.h>
#include <unistd.h>

#include "prudence_ipc.h"

int main(int argc, char **argv)
{
    if (argc < 3) {
        fprintf(stderr, "usage: mapdump x y [radius_m]\n");
        return 2;
    }
    float x = strtof(argv[1], NULL), y = strtof(argv[2], NULL);
    float r = argc > 3 ? strtof(argv[3], NULL) : 3.0f;
    int fd = shm_open(MAP_SHM_NAME, O_RDONLY, 0);
    if (fd < 0) {
        perror("mapdump: " MAP_SHM_NAME);
        return 1;
    }
    const map_shm_t *m = mmap(NULL, sizeof *m, PROT_READ, MAP_SHARED, fd, 0);
    if (m == MAP_FAILED) {
        perror("mapdump: mmap");
        return 1;
    }
    const elevmap_t *e = &m->map;
    int cr = (int)(r / e->cell_m);
    int cx = (int)((x - e->x0) / e->cell_m), cy = (int)((y - e->y0) / e->cell_m);
    printf("map around (%.2f, %.2f), cell %.2f m, %u scans\n", x, y, e->cell_m, m->scans);
    for (int iy = cy + cr; iy >= cy - cr; iy--) {
        for (int ix = cx - cr; ix <= cx + cr; ix++) {
            char ch = ' ';
            if (ix >= 0 && iy >= 0 && ix < EM_N && iy < EM_N) {
                int i = iy * EM_N + ix;
                ch = " .#^"[e->cls[i]];
                if (ix == cx && iy == cy)
                    ch = '@';
            }
            putchar(ch);
        }
        putchar('\n');
    }
    int i = cy * EM_N + cx;
    if (cx >= 0 && cy >= 0 && cx < EM_N && cy < EM_N && e->hits[i])
        printf("centre cell: hits %u z %.2f..%.2f slope %.1f deg class %u\n",
               e->hits[i], e->z_min[i], e->z_max[i], e->slope_deg[i], e->cls[i]);
    return 0;
}
