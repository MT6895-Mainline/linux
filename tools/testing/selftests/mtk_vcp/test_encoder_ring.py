#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0
"""Run the VCP encoder ring consumer and ACK path with scripted firmware events."""
from pathlib import Path
import re
import shutil
import subprocess
import tempfile

vcp = Path(__file__).resolve().parents[4] / 'drivers/media/platform/mediatek/vcodec/vcp'
source = (vcp / 'mtk_vcp_venc.c').read_text()
header = (vcp / 'mtk_vcp_venc.h').read_text()
abi = (vcp / 'mtk_vcp_venc_abi.h').read_text()


def extract(text, first, last):
    start = text.index(first)
    return text[start:text.index(last, start) + len(last)] + '\n'


shim = r'''
#include <assert.h>
#include <errno.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>
typedef uint64_t u64, __le64;
typedef uint32_t u32, __le32;
#define le32_to_cpu(x) (x)
#define le64_to_cpu(x) (x)
#define cpu_to_le32(x) (x)
#define BIT_ULL(x) (1ULL << (x))
#define BUILD_BUG_ON(x) _Static_assert(!(x), #x)
#define dma_rmb() ((void)0)
#define dma_wmb() ((void)0)
#define dev_dbg(...) ((void)0)
#define dev_err_ratelimited(...) ((void)0)
#define READ_ONCE(x) (x)
#define WRITE_ONCE(x,val) do { writes++; (x) = (val); } while (0)
#define msecs_to_jiffies(x) (x)
#define mutex_lock(p) do { assert(!*(p)); *(p) = true; } while (0)
#define mutex_unlock(p) do { assert(*(p)); *(p) = false; } while (0)
#define lockdep_assert_held(p) assert(*(p))
#define reinit_completion(p) (*(p) = false)
#define complete(p) (*(p) = true)
#define completion_done(p) (*(p))
static int writes, wakes, waits;
'''
shim += re.search(r'#define VCP_VENC_BUFFERS .*', header)[0] + '\n'
shim += re.search(r'#define VCP_VENC_PUT_TIMEOUT_MS .*', source)[0] + '\n'
shim += extract(abi, 'struct vcp_venc_ring {', '\n};')
shim += extract(header, 'struct vcp_venc_result {', '\n};')
shim += extract(source, 'struct venc_output {', '\n};')
shim += r'''
struct ops { void (*buffers_ready)(void *, u64); };
struct mtk_vcp_venc { bool rx_lock; struct ops *ops; void *priv; };
struct vsi { struct vcp_venc_ring free; };
struct mtk_vcp_venc_inst {
    struct mtk_vcp_venc *enc;
    struct vsi *vsi;
    bool synchronous, broken, reply, put_buffer;
    int error;
    u64 cookie, frames[VCP_VENC_BUFFERS];
    struct venc_output outputs[VCP_VENC_BUFFERS];
    struct vcp_venc_result done[VCP_VENC_BUFFERS];
    u32 done_read, done_count;
};
static struct vsi vsi;
static struct mtk_vcp_venc_inst inst;
static void ready(void *priv, u64 cookie)
{
    assert(priv == &inst && cookie == inst.cookie);
    wakes++;
}
static struct ops ops = { ready };
static struct mtk_vcp_venc enc = { .ops = &ops, .priv = &inst };
static void reset(void)
{
    memset(&inst, 0, sizeof(inst));
    memset(&vsi, 0, sizeof(vsi));
    inst.enc = &enc;
    inst.vsi = &vsi;
    writes = wakes = waits = 0;
}
'''
shim += extract(source, 'static void venc_fail(', '\n}')
shim += extract(source, 'static int venc_collect_buffers(', '\n}')
shim += r'''
enum arrival { LOST, NOTIFIED, AT_DEADLINE } arrival;
static int wait_for_completion_timeout(bool *completion, int timeout)
{
    struct vcp_venc_ring *r = &vsi.free;
    assert(!enc.rx_lock && !*completion && timeout > 0);
    waits++;
    if (arrival == LOST)
        return 0;
    /* The receiver can run while the submitting thread holds api_lock. */
    mutex_lock(&enc.rx_lock);
    assert(venc_collect_buffers(&inst) == 1);
    ready(&inst, inst.cookie);
    if (arrival == AT_DEADLINE) {
        complete(completion);
        /* Another batch can already be pending when rx_lock is retaken. */
        r->frame[1] = inst.frames[1] = 33;
        r->write = 2;
        r->count = 1;
    }
    mutex_unlock(&enc.rx_lock);
    return arrival == NOTIFIED;
}
'''
shim += extract(source, 'static int venc_finish_submit(', '\n}')
main = r'''
int main(void)
{
    struct vcp_venc_ring *r = &vsi.free;
    int i;

    reset();
    assert(!venc_finish_submit(&inst, 3));
    assert(!writes && !waits && !wakes);
    assert(!venc_finish_submit(&inst, 4));
    assert(!writes && !waits);
    assert(venc_finish_submit(&inst, 2) == -EPROTO && inst.broken);

    for (arrival = LOST; arrival <= AT_DEADLINE; arrival++) {
        reset();
        r->frame[0] = inst.frames[63] = 20;
        r->count = r->write = 1;
        assert(!venc_finish_submit(&inst, 3));
        assert(inst.done_count == 1 && inst.done[0].frame_cookie == 20);
        assert(!inst.frames[63] && r->read == 1 && waits == 1 && wakes == 1);
        assert(r->count == (arrival == AT_DEADLINE));
        assert(writes == 2 && !enc.rx_lock);
    }

    /* Input and bitstream cookies may be released independently.
     * Wrap both the shared and the host queue. */
    reset();
    inst.synchronous = true;
    inst.done_read = r->read = 63;
    r->write = 1;
    r->count = 2;
    r->bitstream[63] = inst.outputs[63].cookie = 10;
    r->bytes[63] = inst.outputs[63].size = 100;
    r->frame[0] = inst.frames[3] = 11;
    assert(!venc_finish_submit(&inst, 3));
    assert(inst.done[63].bytes == 100 && inst.done[0].frame_cookie == 11);
    assert(inst.done_count == 2 && !inst.outputs[63].cookie && !inst.frames[3]);
    assert(r->read == 1 && !r->count && !waits && !wakes);

    /* A bad second return must preserve all ownership, even for slot 63. */
    for (i = 0; i < 6; i++) {
        reset();
        r->count = r->write = 2;
        r->frame[0] = inst.frames[63] = 42;
        r->bitstream[0] = inst.outputs[63].cookie = 43;
        r->bytes[0] = inst.outputs[63].size = 99;
        switch (i) {
        case 0: r->frame[1] = 42; break;
        case 1: r->bitstream[1] = 43; break;
        case 2: r->frame[1] = 500; break;
        case 3: r->bitstream[1] = inst.outputs[1].cookie = 44; r->bytes[1] = 1; break;
        case 4: r->write = 1; break;
        case 5: break;
        }
        assert(venc_finish_submit(&inst, 2) == -EPROTO);
        assert(inst.broken && inst.reply && !inst.done_count && !writes);
        assert(inst.frames[63] == 42 && inst.outputs[63].cookie == 43);
        assert(!r->read && r->count == 2);
    }
    reset();
    inst.done_count = 64;
    r->frame[0] = inst.frames[1] = 88;
    r->write = r->count = 1;
    assert(venc_finish_submit(&inst, 2) == -EPROTO);
    assert(inst.done_count == 64 && inst.frames[1] == 88 && !writes);
    return 0;
}
'''
with tempfile.TemporaryDirectory(prefix='vcp-venc-') as tmp:
    path = Path(tmp)
    (path / 'ring.c').write_text(shim + main)
    subprocess.run([shutil.which('clang') or 'cc', '-Wall', '-Wextra', '-Werror',
                    '-fsanitize=address,undefined', str(path / 'ring.c'),
                    '-o', str(path / 'ring')], check=True)
    subprocess.run([str(path / 'ring')], check=True)
    print('PASS: VENC ACK/PUT timing, lost notification, wrap and batch validation')
