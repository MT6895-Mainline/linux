#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0
"""Exercise the VCP adaptor's MML submission and completion paths on the host."""
from pathlib import Path
import shutil
import subprocess
import tempfile

root = Path(__file__).resolve().parents[4]
core = (root / 'drivers/gpu/drm/mediatek/mml/mtk-mml-core.c').read_text()


def function(signature):
    start = core.index(signature + '(')
    return core[start:core.index('\n}', start) + 2] + '\n'


shim = r'''
#include <assert.h>
#include <errno.h>
#include <stdatomic.h>
#include <stdbool.h>
#include <stdio.h>

typedef unsigned int u32;
typedef int s32;
#define BIT(i) (1U << (i))
#define MML_TASK_INITIAL 0
#define has_cfg_op(c, op) ((c)->op)
#define atomic_set atomic_store
#define atomic_read atomic_load
#undef atomic_fetch_or
#define atomic_fetch_or(mask, ptr) atomic_fetch_or_explicit(ptr, mask, memory_order_seq_cst)
#define cmpxchg(p, old, val) do { int x = (old); atomic_compare_exchange_strong(p, &x, val); } while (0)
#define mml_trace_begin(...) ((void)0)
#define mml_trace_end() ((void)0)
#define mml_msg(...) ((void)0)
#define mml_mmp(tag, flag, id, ...) ((void)(id))
#define dump_inout(t) ((void)0)
#define kref_get(ref) assert(0)
#define core_buffer_map(t) assert(0)
#define core_signal_fence(t) assert(0 == (t)->fence)
#define flush_work(w) ((void)0)

struct iommu_domain { int id; } shared, other;
#define iommu_get_domain_for_dev(d) (d)
struct mml_comp { bool buf_map; struct iommu_domain *dev; };
struct client { int chan; };
struct mml_topology_path {
    struct { struct mml_comp *comp; } nodes[2];
    u32 node_cnt;
    struct client *clt;
};
struct mml_task;
struct mml_frame_config;
struct mml_task_ops {
    void (*frame_done)(struct mml_task *);
    void (*frame_err)(struct mml_task *);
    void (*submit_done)(struct mml_task *);
    void (*queue)(struct mml_task *, u32);
    void (*kt_setsched)(void *);
};
struct mml_config_ops {
    void (*get)(struct mml_frame_config *);
    void (*put)(struct mml_frame_config *);
};
struct mml_frame_config {
    bool dual, nocmd;
    struct mml_topology_path *path[2];
    struct mml_task_ops *task_ops;
    struct mml_config_ops *cfg_ops;
    int ctx_kt_done, wq_done;
};
struct mml_task {
    struct mml_frame_config *config;
    struct { u32 jobid; } job;
    struct { struct iommu_domain *mapped_dev; } buf;
    atomic_uint pipe_done;
    atomic_int err;
    int state, fence, kt_work_done, wq_work_done, pkts[2];
    void *ctx;
};

static int select_err, queued, finished, cancelled, submitted;
static int topology_select_path(struct mml_frame_config *cfg)
{ (void)cfg; return select_err; }
static void core_config_pipe(struct mml_task *t, u32 pipe)
{ submitted |= BIT(pipe); t->pkts[pipe] = pipe + 1; }
static void frame_done(struct mml_task *t) { (void)t; finished++; }
static void queue_work(int wq, int *item)
{ assert(wq && item); queued++; }
#define kthread_queue_work queue_work
static void cmdq_mbox_thread_remove_task(int chan, int pkt)
{ assert(chan + 1 == pkt); cancelled |= BIT(chan); }
'''

test = r'''
int main(void)
{
    struct mml_task_ops ops = { .queue = core_config_pipe, .frame_done = frame_done };
    struct client clients[] = {{0}, {1}};
    struct mml_comp dma[] = {{true, &shared}, {true, &shared}};
    struct mml_topology_path paths[] = {
        { .nodes = {{&dma[0]}}, .node_cnt = 1, .clt = &clients[0] },
        { .nodes = {{&dma[1]}}, .node_cnt = 1, .clt = &clients[1] },
    };
    struct mml_frame_config cfg = {
        .dual = true, .path = {&paths[0], &paths[1]}, .task_ops = &ops, .wq_done = 1,
    };
    struct mml_task t = { .config = &cfg, .buf.mapped_dev = &shared };

    /* An early failure has no IRQ. Signal the caller without starting either pipe. */
    select_err = -ENODEV;
    core_config_task(&t);
    assert(t.err == -ENODEV && finished == 1 && !submitted && !queued);
    select_err = 0;
    dma[1].dev = &other;
    core_config_task(&t);
    assert(t.err == -EXDEV && finished == 2 && !submitted && !queued);
    dma[1].dev = &shared;
    cfg.nocmd = true;
    core_config_task(&t);
    assert(t.err == -EOPNOTSUPP && finished == 3 && !submitted && !queued);
    cfg.nocmd = false;

    for (int first = 0; first < 2; first++) {
        queued = submitted = cancelled = 0;
        core_config_task(&t);
        assert(submitted == 3 && !t.err && !t.pipe_done);
        /* A synchronous allocation failure can also invoke the CMDQ callback. */
        core_taskdone_check(&t, first, -ENOMEM);
        core_taskdone_check(&t, first, -ENOMEM);
        assert(!queued);
        mml_core_cancel_task(&t);
        assert(cancelled == (int)BIT(1 - first));
        core_taskdone_check(&t, 1 - first, -ETIMEDOUT);
        assert(queued == 1 && t.err == -ENOMEM);
        core_taskdone_check(&t, 1 - first, 0);
        assert(queued == 1);
        t.state = 1;
    }

    queued = submitted = 0;
    core_config_task(&t);
    core_taskdone_check(&t, 1, 0);
    assert(!queued);
    core_taskdone_check(&t, 0, 0);
    assert(queued == 1 && !t.err);
    queued = submitted = 0;
    cfg.dual = false;
    core_config_task(&t);
    core_taskdone_check(&t, 0, -ETIMEDOUT);
    assert(submitted == 1 && queued == 1 && t.err == -ETIMEDOUT);
    puts("PASS: MML domain checks, early errors, dual completion, cancellation and reuse");
    return 0;
}
'''

with tempfile.TemporaryDirectory(prefix='vcp-mml-') as tmp:
    path = Path(tmp)
    functions = ''.join(function(sig) for sig in (
        'static void core_frame_done', 'static void core_taskdone_check',
        'static int core_check_domain', 'static void core_config_task',
        'void mml_core_cancel_task'))
    (path / 'test.c').write_text(shim + functions + test)
    subprocess.run([shutil.which('clang') or 'cc', '-std=gnu11', '-Wall', '-Wextra',
                    '-Werror', '-fsanitize=address,undefined', str(path / 'test.c'),
                    '-o', str(path / 'test')], check=True)
    subprocess.run([str(path / 'test')], check=True, timeout=10)
