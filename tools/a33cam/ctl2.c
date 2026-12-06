#include <stdio.h>
#include <string.h>
#include <errno.h>
#include <stdint.h>
#include <fcntl.h>
#include <unistd.h>
#include <sys/ioctl.h>

/* kernel 3.4 layouts */
struct old_ext_control {
    uint32_t id;
    uint32_t size;
    uint32_t reserved2[1];
    union { int32_t value; int64_t value64; char *string; void *ptr; } u;
} __attribute__((packed));

struct old_ext_controls {
    uint32_t ctrl_class;
    uint32_t count;
    uint32_t error_idx;
    uint32_t reserved[2];
    struct old_ext_control *controls;
};

#define OLD_G_EXT_CTRLS _IOWR('V', 71, struct old_ext_controls)
#define OLD_S_EXT_CTRLS _IOWR('V', 72, struct old_ext_controls)

static int xioctl(int fd, unsigned long req, void *arg){int r;do{r=ioctl(fd,req,arg);}while(r==-1&&errno==EINTR);return r;}

int main(int argc, char **argv){
    int fd = open("/dev/video0", O_RDWR);
    if (fd < 0) { perror("open"); return 1; }
    uint32_t ids[8]; int32_t vals[8]; int n = 0;
    for (int i = 1; i < argc && n < 8; i++) {
        unsigned id; int val;
        if (sscanf(argv[i], "%i=%d", &id, &val) == 2) { ids[n]=(uint32_t)id; vals[n]=val; n++; }
    }
    if (n == 0) { fprintf(stderr, "usage: ctl2 id=val ...\n"); return 1; }

    struct old_ext_control ec[8]; memset(ec,0,sizeof ec);
    for (int i=0;i<n;i++){ ec[i].id=ids[i]; ec[i].size=0; ec[i].u.value=vals[i]; }
    struct old_ext_controls ecs; memset(&ecs,0,sizeof ecs);
    ecs.ctrl_class = 0; ecs.count = n; ecs.controls = ec;

    errno=0;
    if (xioctl(fd, OLD_S_EXT_CTRLS, &ecs) < 0) {
        fprintf(stderr, "S_EXT_CTRLS FAIL errno=%d(%s) err_idx=%u\n", errno, strerror(errno), ecs.error_idx);
        return 1;
    }
    printf("S_EXT_CTRLS OK\n");

    /* read back via G_EXT_CTRLS */
    struct old_ext_control rc[8]; memset(rc,0,sizeof rc);
    for (int i=0;i<n;i++){ rc[i].id=ids[i]; rc[i].size=0; }
    struct old_ext_controls rcs; memset(&rcs,0,sizeof rcs);
    rcs.ctrl_class=0; rcs.count=n; rcs.controls=rc;
    if (xioctl(fd, OLD_G_EXT_CTRLS, &rcs) == 0)
        for (int i=0;i<n;i++) printf("read id=0x%x = %d\n", ids[i], rc[i].u.value);
    else perror("G_EXT_CTRLS");
    return 0;
}
