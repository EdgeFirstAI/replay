// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Au-Zone Technologies Inc.

// Decoder functions of libvideostream without a decoder. Each call is written
// to the file named by STUB_LOG. Creating a decoder takes 1.5 s, and each
// decode call takes 100 ms until the decoder gets its first key frame.
//
// STUB_CREATE_FAILS: number of times that no decoder can be created
// STUB_FAIL_AT:      decode call from which the first decoder fails
// STUB_FAIL_MS:      time that each of these failed calls takes
// STUB_HOLD:         number of pictures that stay in the decoder
// STUB_HOLD_MORE_FROM: picture from which one more stays in the decoder
// STUB_READY_FIRST:  a key frame releases the pictures before it, and a
//                    released picture is returned before data is taken
// STUB_LOSE:         picture that is never returned
// STUB_LOSE_EVERY:   pictures divisible by this number are never returned
// STUB_SKIP_FROM:    picture from which none is returned until a key frame
// STUB_BUFFERS:      number of buffers instead of eight
// STUB_RESIZE_AT:    picture before which the buffers are replaced by new ones
// STUB_SILENT:       the first decoder returns no pictures
//
// The width of a picture is the byte before the last one of its data. It is
// also written to the buffer of the picture, which is the first free one of
// eight. A buffer is free again when a frame with its number is released, which
// is written to the log. Pictures wait for a free buffer, and are not returned
// before they have one. While the first picture waits, calls take 100 ms and fail
// when four pictures wait. With the Hantro backend they take no data instead.

#define _GNU_SOURCE
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>
#include <unistd.h>

#define MAX_PICTURES 256
#define BUFFERS 8
#define INPUTS 4

struct picture {
    int width;
    int buffer;
    int handle;
};

static int decoder;
static int created;
static int is_hantro;
static int calls;
static int has_key_frame;
static struct picture pictures[MAX_PICTURES];
static int buffers[BUFFERS];
static int is_used[BUFFERS];
static int first_picture;
static int end_decoded;
static int end_picture;
static int end_released;
static int held;

static int
setting(const char* name)
{
    const char* value = getenv(name);
    return value ? atoi(value) : 0;
}

static int
buffer_count(void)
{
    return getenv("STUB_BUFFERS") ? setting("STUB_BUFFERS") : BUFFERS;
}

static void
replace_buffers(void)
{
    for (int i = 0; i < BUFFERS; i++) {
        if (buffers[i]) { close(buffers[i]); }
        buffers[i] = memfd_create("picture", MFD_CLOEXEC);
        is_used[i] = 0;
    }
}

static void
write_log(const char* call, const char* detail, unsigned int number)
{
    FILE* log = fopen(getenv("STUB_LOG"), "a");
    fprintf(log, "%s %s %u\n", call, detail, number);
    fclose(log);
}

void*
vsl_decoder_create_ex(uint32_t codec, int fps, uint32_t backend)
{
    (void) codec;
    (void) fps;
    const char* device = getenv("VSL_V4L2_DECODER_DEV");
    write_log("create", device && *device ? device : "-", backend);
    if (created++ < setting("STUB_CREATE_FAILS")) { return NULL; }
    usleep(1500 * 1000);
    calls         = 0;
    is_hantro     = backend == 1;
    has_key_frame = 0;
    first_picture = end_decoded = end_picture = end_released = 0;
    replace_buffers();
    return &decoder;
}

static int
is_lost(int picture, const char* kind)
{
    static int skips;
    if (getenv("STUB_SKIP_FROM")) {
        if (picture == setting("STUB_SKIP_FROM")) { skips = 1; }
        if (!strcmp(kind, "key")) { skips = 0; }
    }
    int every = setting("STUB_LOSE_EVERY");
    return skips || (every && picture % every == 0) ||
           (getenv("STUB_LOSE") && picture == setting("STUB_LOSE"));
}

static const char*
kind_of(const uint8_t* bytes, unsigned int length)
{
    if (length <= 4 || memcmp(bytes, "\0\0\0\1", 4)) { return "other"; }
    switch (bytes[4] & 0x1f) {
    case 7: return length > 9 && bytes[9] == 0x65 ? "key" : "set";
    default: return "delta";
    }
}

// Writes the waiting pictures to free buffers.
static void
decode_waiting(void)
{
    for (int i = 0; i < buffer_count() && end_decoded < end_picture; i++) {
        if (is_used[i]) { continue; }
        struct picture* picture = &pictures[end_decoded++ % MAX_PICTURES];
        uint8_t         width   = picture->width;
        picture->buffer         = i;
        picture->handle         = buffers[i];
        is_used[i]              = 1;
        if (pwrite(buffers[i], &width, 1, 0) != 1) { abort(); }
    }
}

// Adds the picture of each message in the data.
static void
take(const uint8_t* bytes, unsigned int length)
{
    static int more;
    while (length > 0) {
        unsigned int end = 1;
        while (end < length &&
               (length - end < 4 || memcmp(bytes + end, "\0\0\0\1", 4))) {
            end++;
        }
        const char* kind = kind_of(bytes, end);
        if (!strcmp(kind, "key")) { end_released = end_picture; }
        if (!strcmp(kind, "key") || !strcmp(kind, "delta")) {
            int picture = bytes[end - 2];
            if (getenv("STUB_RESIZE_AT") &&
                picture == setting("STUB_RESIZE_AT")) {
                replace_buffers();
            }
            if (!is_lost(picture, kind)) {
                pictures[end_picture++ % MAX_PICTURES].width = picture;
            }
            if (getenv("STUB_HOLD_MORE_FROM") &&
                picture == setting("STUB_HOLD_MORE_FROM")) {
                more = 1;
            }
        }
        bytes += end;
        length -= end;
    }
    held = setting("STUB_HOLD") + more;
}

// Consumes the data, except for a last byte 0xEE.
int
vsl_decode_frame(void*         dec,
                 const void*   data,
                 unsigned int  length,
                 size_t*       used,
                 void**        frame)
{
    (void) dec;
    const uint8_t* bytes = data;
    const char*    kind  = kind_of(bytes, length);
    *used  = 0;
    *frame = NULL;
    calls++;
    if (created == 1 && setting("STUB_FAIL_AT") &&
        calls >= setting("STUB_FAIL_AT")) {
        write_log("error", kind, length);
        usleep(setting("STUB_FAIL_MS") * 1000);
        return 1;
    }

    write_log("decode", kind, length);
    if (!strcmp(kind, "key")) { has_key_frame = 1; }
    if (!has_key_frame) { usleep(100 * 1000); }
    int ready_first = setting("STUB_READY_FIRST");
    if (ready_first && first_picture < end_released &&
        first_picture < end_decoded) {
        *frame = &pictures[first_picture++ % MAX_PICTURES];
        return 4;
    }
    int waiting = first_picture == end_decoded ? end_picture - end_decoded : 0;
    if (is_hantro && waiting > 0) { return 0; }
    if (waiting >= INPUTS) {
        usleep(100 * 1000);
        return 1;
    }
    *used = bytes[length - 1] == 0xEE ? length - 1 : length;

    if (created == 1 && setting("STUB_SILENT")) { return 0; }
    take(bytes, length);
    decode_waiting();
    if (first_picture == end_decoded) {
        if (end_decoded < end_picture) { usleep(100 * 1000); }
        return 0;
    }
    if (end_picture - first_picture <= held &&
        !(ready_first && first_picture < end_released)) {
        return 0;
    }
    *frame = &pictures[first_picture++ % MAX_PICTURES];
    return 4;
}

int
vsl_decoder_release(void* dec)
{
    (void) dec;
    write_log("release", "-", 0);
    return 0;
}

void
vsl_frame_release(void* frame)
{
    int buffer = ((struct picture*) frame)->buffer;
    write_log("return", "-", buffer);
    is_used[buffer] = 0;
    decode_waiting();
}

int
vsl_frame_handle(const void* frame)
{
    return ((const struct picture*) frame)->handle;
}

int
vsl_frame_width(const void* frame)
{
    return ((const struct picture*) frame)->width;
}

int
vsl_frame_height(const void* frame)
{
    (void) frame;
    return 2;
}

int
vsl_frame_stride(const void* frame)
{
    (void) frame;
    return 256;
}

uint32_t
vsl_frame_fourcc(const void* frame)
{
    (void) frame;
    return 'N' | 'V' << 8 | '1' << 16 | '2' << 24;
}
