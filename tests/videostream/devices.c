// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Au-Zone Technologies Inc.

// Stand-in for the V4L2 devices of a system, loaded with LD_PRELOAD. Each
// letter of STUB_DEVICES is one device, from /dev/video0 on: "c" captures,
// "e" encodes and "d" decodes. Devices of the machine are hidden. Each
// request to a device is written to the file named by STUB_LOG.

#define _GNU_SOURCE
#include <dirent.h>
#include <dlfcn.h>
#include <errno.h>
#include <fcntl.h>
#include <linux/videodev2.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>

#define MAX_FD 1024

static char device_of[MAX_FD];
static int  number_of[MAX_FD];
static DIR* dev_dir;
static int  next_device;

static void
write_log(const char* request, int number)
{
    FILE* log = fopen(getenv("STUB_LOG"), "a");
    fprintf(log, "device %d %s\n", number, request);
    fclose(log);
}

DIR*
opendir(const char* path)
{
    DIR* (*next)(const char*) = dlsym(RTLD_NEXT, "opendir");
    DIR* dir                  = next(path);
    if (dir && !strcmp(path, "/dev")) {
        dev_dir     = dir;
        next_device = 0;
    }
    return dir;
}

struct dirent64*
readdir64(DIR* dir)
{
    static struct dirent64 fake;
    struct dirent64* (*next)(DIR*) = dlsym(RTLD_NEXT, "readdir64");
    struct dirent64* entry;
    do {
        entry = next(dir);
    } while (entry && dir == dev_dir && !strncmp(entry->d_name, "video", 5));

    const char* devices = getenv("STUB_DEVICES");
    if (entry || dir != dev_dir || !devices || !devices[next_device]) {
        return entry;
    }
    fake.d_ino    = 1;
    fake.d_reclen = sizeof(fake);
    fake.d_type   = DT_CHR;
    snprintf(fake.d_name, sizeof(fake.d_name), "video%d", next_device++);
    return &fake;
}

int
open64(const char* path, int flags, ...)
{
    va_list args;
    va_start(args, flags);
    int mode = va_arg(args, int);
    va_end(args);

    int (*next)(const char*, int, ...) = dlsym(RTLD_NEXT, "open64");
    const char* devices = getenv("STUB_DEVICES");
    int         number;
    if (sscanf(path, "/dev/video%d", &number) != 1) {
        return next(path, flags, mode);
    }
    if (!devices || number < 0 || number >= (int) strlen(devices)) {
        errno = ENOENT;
        return -1;
    }
    int fd = next("/dev/null", flags, mode);
    if (fd >= 0 && fd < MAX_FD) {
        device_of[fd] = devices[number];
        number_of[fd] = number;
    }
    return fd;
}

int
ioctl(int fd, unsigned long request, ...)
{
    va_list args;
    va_start(args, request);
    void* arg = va_arg(args, void*);
    va_end(args);

    char device = fd >= 0 && fd < MAX_FD ? device_of[fd] : 0;
    if (!device || _IOC_TYPE(request) != 'V') {
        int (*next)(int, unsigned long, ...) = dlsym(RTLD_NEXT, "ioctl");
        return next(fd, request, arg);
    }
    if (request == VIDIOC_QUERYCAP) {
        struct v4l2_capability* cap = arg;
        write_log("QUERYCAP", number_of[fd]);
        cap->device_caps = V4L2_CAP_STREAMING;
        cap->device_caps |=
            device == 'c' ? V4L2_CAP_VIDEO_CAPTURE : V4L2_CAP_VIDEO_M2M;
        cap->capabilities =
            cap->device_caps | V4L2_CAP_VIDEO_M2M | V4L2_CAP_DEVICE_CAPS;
        return 0;
    }
    if (request == VIDIOC_ENUM_FMT) {
        struct v4l2_fmtdesc* format = arg;
        write_log("ENUM_FMT", number_of[fd]);
        if (format->type == V4L2_BUF_TYPE_VIDEO_OUTPUT && format->index == 0) {
            format->pixelformat =
                device == 'd' ? V4L2_PIX_FMT_H264 : V4L2_PIX_FMT_NV12;
            return 0;
        }
    } else {
        write_log("other", number_of[fd]);
    }
    errno = EINVAL;
    return -1;
}
