// SPDX-License-Identifier: GPL-2.0
/*
 * Copyright (c) 2021 MediaTek Inc.
 * MT6895 APUSYS midware/2.0 RV, adapted for Linux DMA-BUF heaps.
 */
#include <linux/capability.h>
#include <linux/dma-buf.h>
#include <linux/dma-fence.h>
#include <linux/dma-heap.h>
#include <linux/dma-mapping.h>
#include <linux/file.h>
#include <linux/module.h>
#include <linux/slab.h>
#include <linux/sync_file.h>
#include <linux/uaccess.h>
#include <linux/unaligned.h>

#include "apu.h"

struct mdw_page {
	void *cpu;
	dma_addr_t da;
};

struct mdw_vmap {
	struct dma_buf *buf;
	struct iosys_map addr;
};

struct mdw_cache {
	struct mdw_page cmd, payload;
	struct mdw_vmap vmaps[4];
	unsigned int next_vmap;
};

struct apu_file {
	struct apu *apu;
	struct mutex lock;
	u64 id;
	struct list_head mappings;
	struct mdw_cache cache;
};

struct apu_map {
	struct list_head node;
	struct dma_buf *buf;
	struct dma_buf_attachment *attach;
	struct sg_table *sgt;
	unsigned int users;
	bool high;
	bool explicit_sync;
};

static int mdw_query(struct apu *apu, u32 op, u32 type)
{
	struct mdw_ipi_msg msg = { .id = MDW_IPI_HANDSHAKE, .h.h_id = op };
	struct mdw_hs_out *out;
	int ret;

	if (op == MDW_IPI_HANDSHAKE_BASIC_INFO) {
		msg.h.basic.stat_iova = apu->stat_da;
		msg.h.basic.stat_size = sizeof(struct mdw_stat);
	} else {
		msg.h.dev.type = type;
	}
	ret = apu_xfer(apu, &msg);
	if (ret)
		return ret;
	if (msg.h.h_id != op)
		return -EPROTO;

	switch (op) {
	case MDW_IPI_HANDSHAKE_BASIC_INFO:
		apu->info.basic.version = 2;
		apu->info.basic.dev_bitmask = msg.h.basic.dev_bmp;
		apu->info.basic.mem_bitmask = msg.h.basic.mem_bmp;
		apu->info.basic.meta_size = MDW_DEV_META_SIZE;
		dev_info(apu->dev, "RV v%u engines=%#llx memory=%#llx\n",
			 msg.h.basic.version, msg.h.basic.dev_bmp, msg.h.basic.mem_bmp);
		break;
	case MDW_IPI_HANDSHAKE_DEV_NUM:
		if (msg.h.dev.type != type)
			return -EPROTO;
		out = &apu->engines[type];
		out->dev.type = type;
		out->dev.num = msg.h.dev.num;
		memcpy(out->dev.meta, msg.h.dev.meta, sizeof(out->dev.meta));
		break;
	case MDW_IPI_HANDSHAKE_MEM_INFO:
		if (msg.h.mem.type != type)
			return -EPROTO;
		out = &apu->mem[type];
		out->mem.type = type;
		out->mem.size = msg.h.mem.size;
		if (type == MDW_MEM_TYPE_VLM)
			out->mem.start = msg.h.mem.start;
		break;
	}
	return 0;
}

static int mdw_discover(struct apu *apu)
{
	int ret;

	ret = mdw_query(apu, MDW_IPI_HANDSHAKE_BASIC_INFO, 0);
	if (ret)
		return ret;
	for (int i = 0; i < ARRAY_SIZE(apu->engines); i++) {
		if (!(apu->info.basic.dev_bitmask & BIT_ULL(i)))
			continue;
		ret = mdw_query(apu, MDW_IPI_HANDSHAKE_DEV_NUM, i);
		if (ret)
			return ret;
	}
	for (int i = 0; i < ARRAY_SIZE(apu->mem); i++) {
		if (!(apu->info.basic.mem_bitmask & BIT_ULL(i)))
			continue;
		ret = mdw_query(apu, MDW_IPI_HANDSHAKE_MEM_INFO, i);
		if (ret)
			return ret;
	}
	if (!apu->engines[APU_MDLA].dev.num)
		return -ENODEV;
	dev_info(apu->dev, "MDLA cores=%u MVPU cores=%u\n",
		 apu->engines[APU_MDLA].dev.num, apu->engines[APU_MVPU].dev.num);
	apu->ready = true;
	return 0;
}

static int mdw_handshake(struct apu *apu, void __user *arg)
{
	union mdw_hs_args hs;
	struct mdw_hs_out *out;
	u32 type;

	if (copy_from_user(&hs, arg, sizeof(hs)))
		return -EFAULT;
	switch (hs.in.op) {
	case MDW_HS_IOCTL_OP_BASIC:
		out = &apu->info;
		break;
	case MDW_HS_IOCTL_OP_DEV:
		type = hs.in.dev.type;
		if (type >= ARRAY_SIZE(apu->engines) ||
		    !(apu->info.basic.dev_bitmask & BIT_ULL(type)))
			return -EINVAL;
		out = &apu->engines[type];
		break;
	case MDW_HS_IOCTL_OP_MEM:
		type = hs.in.mem.type;
		if (type >= ARRAY_SIZE(apu->mem))
			return -EINVAL;
		out = &apu->mem[type];
		break;
	default:
		return -EINVAL;
	}
	return copy_to_user(arg, out, sizeof(*out)) ? -EFAULT : 0;
}

static void mdw_unmap(struct apu_map *map)
{
	if (map->sgt)
		dma_buf_unmap_attachment_unlocked(map->attach, map->sgt, DMA_BIDIRECTIONAL);
	if (map->attach)
		dma_buf_detach(map->buf, map->attach);
	dma_buf_put(map->buf);
	list_del(&map->node);
	kfree(map);
}

static struct apu_map *mdw_new_map(struct apu_file *ctx, struct dma_buf *buf, bool high)
{
	struct apu_map *map = kzalloc_obj(*map);

	if (!map)
		return NULL;
	get_dma_buf(buf);
	map->buf = buf;
	map->high = high;
	/*
	 * The MT6895 mtk_mm heap uses explicit DMA_BUF_IOCTL_SYNC. Its
	 * exporter syncs every mapped attachment on CPU ownership changes.
	 * Keep both passes for MDW allocations and all other exporters.
	 */
	map->explicit_sync = buf->ops->begin_cpu_access && buf->ops->end_cpu_access &&
			     buf->exp_name && !strcmp(buf->exp_name, "mtk_mm");
	list_add(&map->node, &ctx->mappings);
	return map;
}

static int mdw_alloc(struct apu_file *ctx, struct mdw_mem_in *in, void __user *arg)
{
	union mdw_mem_args out = {};
	struct apu_map *map = NULL;
	struct dma_heap *heap;
	struct dma_buf *buf;
	int fd, ret;

	if (in->alloc.type != MDW_MEM_TYPE_MAIN)
		return -EOPNOTSUPP;
	if (!in->alloc.size || in->alloc.align > PAGE_SIZE)
		return -EINVAL;
	heap = dma_heap_find("system");
	if (!heap)
		return -ENODEV;
	buf = dma_heap_buffer_alloc_dmabuf(heap, in->alloc.size, O_RDWR | O_CLOEXEC, 0);
	if (IS_ERR(buf))
		return PTR_ERR(buf);

	fd = get_unused_fd_flags(O_CLOEXEC);
	if (fd < 0) {
		dma_buf_put(buf);
		return fd;
	}
	if (in->alloc.flags & F_MDW_MEM_HIGHADDR) {
		map = mdw_new_map(ctx, buf, true);
		if (!map) {
			ret = -ENOMEM;
			goto fail;
		}
	}
	out.out.alloc.handle = fd;
	if (copy_to_user(arg, &out, sizeof(out))) {
		ret = -EFAULT;
		if (map)
			mdw_unmap(map);
		goto fail;
	}
	fd_install(fd, buf->file);
	return 0;
fail:
	put_unused_fd(fd);
	dma_buf_put(buf);
	return ret;
}

static int mdw_attach(struct apu_file *ctx, struct apu_map *map)
{
	struct device *dev = map->high ? ctx->apu->data : ctx->apu->dev;
	struct dma_buf_attachment *attach;
	struct sg_table *sgt;
	struct scatterlist *sg;
	dma_addr_t expected;
	int i;

	attach = dma_buf_attach(map->buf, dev);
	if (IS_ERR(attach))
		return PTR_ERR(attach);
	map->attach = attach;
	sgt = dma_buf_map_attachment_unlocked(attach, DMA_BIDIRECTIONAL);
	if (IS_ERR(sgt))
		return PTR_ERR(sgt);
	map->sgt = sgt;

	/* A middleware handle has exactly one linear device address. */
	expected = sg_dma_address(sgt->sgl);
	for_each_sgtable_dma_sg(sgt, sg, i) {
		if (sg_dma_address(sg) != expected)
			return -ERANGE;
		expected += sg_dma_len(sg);
	}
	if (expected - sg_dma_address(sgt->sgl) < map->buf->size)
		return -ERANGE;
	return 0;
}

static struct dma_buf *mdw_buf_get(u64 handle)
{
	return handle > INT_MAX ? ERR_PTR(-EBADF) : dma_buf_get(handle);
}

static int mdw_mem(struct apu_file *ctx, void __user *arg)
{
	union mdw_mem_args req, out = {};
	struct apu_map *map = NULL, *item;
	struct dma_buf *buf;
	int ret = 0;

	if (copy_from_user(&req, arg, sizeof(req)))
		return -EFAULT;
	if (req.in.op == MDW_MEM_IOCTL_ALLOC)
		return mdw_alloc(ctx, &req.in, arg);
	if (req.in.op != MDW_MEM_IOCTL_MAP && req.in.op != MDW_MEM_IOCTL_UNMAP)
		return -EOPNOTSUPP;

	buf = mdw_buf_get(req.in.map.handle);
	if (IS_ERR(buf))
		return PTR_ERR(buf);
	list_for_each_entry(item, &ctx->mappings, node) {
		if (item->buf == buf) {
			map = item;
			break;
		}
	}
	if (req.in.op == MDW_MEM_IOCTL_UNMAP) {
		if (!map || !map->users)
			ret = -EINVAL;
		else if (!--map->users)
			mdw_unmap(map);
		goto out;
	}
	if (req.in.map.size > buf->size || (map && map->users == UINT_MAX)) {
		ret = -EINVAL;
		goto out;
	}
	if (!map)
		map = mdw_new_map(ctx, buf, false);
	if (!map) {
		ret = -ENOMEM;
		goto out;
	}
	if (!map->users) {
		ret = mdw_attach(ctx, map);
		if (ret) {
			mdw_unmap(map);
			goto out;
		}
	}
	out.out.map.device_va = sg_dma_address(map->sgt->sgl);
	out.out.map.type = MDW_MEM_TYPE_MAIN;
	if (copy_to_user(arg, &out, sizeof(out))) {
		if (!map->users)
			mdw_unmap(map);
		ret = -EFAULT;
	} else {
		map->users++;
	}
out:
	dma_buf_put(buf);
	return ret;
}

#define MDW_MAX_SC	64
#define MDW_MAX_CB	1024
#define MDW_MAX_BYTES	SZ_16M

struct mdw_buffer {
	struct dma_buf *buf;
	u32 offset, size, direction;
};

static void mdw_drop_vmap(struct mdw_vmap *v)
{
	if (!v->buf)
		return;
	dma_buf_vunmap_unlocked(v->buf, &v->addr);
	dma_buf_put(v->buf);
	v->buf = NULL;
}

/*
 * Cache only single-page MDW commands and execution records. Hold a
 * reference to the object, since userspace can immediately reuse an fd.
 */
static struct iosys_map *mdw_cmd_vmap(struct mdw_cache *cache, struct dma_buf *buf,
				      struct iosys_map *tmp)
{
	struct mdw_vmap *v;
	int ret;

	if (!cache || buf->size != PAGE_SIZE || !buf->exp_name ||
	    strcmp(buf->exp_name, "system")) {
		ret = dma_buf_vmap_unlocked(buf, tmp);
		return ret ? ERR_PTR(ret) : tmp;
	}

	for (int i = 0; i < ARRAY_SIZE(cache->vmaps); i++)
		if (cache->vmaps[i].buf == buf)
			return &cache->vmaps[i].addr;

	v = &cache->vmaps[cache->next_vmap++ % ARRAY_SIZE(cache->vmaps)];
	mdw_drop_vmap(v);
	ret = dma_buf_vmap_unlocked(buf, &v->addr);
	if (ret)
		return ERR_PTR(ret);
	get_dma_buf(buf);
	v->buf = buf;
	return &v->addr;
}

static int mdw_copy(struct mdw_cache *cache, struct dma_buf *buf, void *local,
		    size_t size, bool write)
{
	struct iosys_map tmp, *vmap;
	int ret, end;

	ret = dma_buf_begin_cpu_access(buf, DMA_BIDIRECTIONAL);
	if (ret)
		return ret;
	vmap = mdw_cmd_vmap(cache, buf, &tmp);
	if (IS_ERR(vmap)) {
		ret = PTR_ERR(vmap);
	} else {
		if (write)
			iosys_map_memcpy_to(vmap, 0, local, size);
		else
			iosys_map_memcpy_from(local, vmap, 0, size);
		if (vmap == &tmp)
			dma_buf_vunmap_unlocked(buf, vmap);
	}
	end = dma_buf_end_cpu_access(buf, DMA_BIDIRECTIONAL);
	return ret ?: end;
}

/* Kahn's algorithm, bounded by the 64-bit firmware completion bitmap. */
static bool mdw_valid_graph(u8 *adj, u32 n)
{
	u8 indegree[MDW_MAX_SC] = {};
	u8 queue[MDW_MAX_SC];
	int head = 0, tail = 0;

	for (int i = 0; i < n; i++) {
		adj[i * n + i] = 0;
		for (int j = 0; j < n; j++)
			if (adj[i * n + j])
				indegree[j]++;
	}
	for (int i = 0; i < n; i++)
		if (!indegree[i])
			queue[tail++] = i;
	while (head < tail) {
		int row = queue[head++] * n;

		for (int j = 0; j < n; j++)
			if (adj[row + j] && !--indegree[j])
				queue[tail++] = j;
	}
	return tail == n;
}

static int mdw_subcmd(struct mdw_rv_msg_sc *sc, const struct mdw_subcmd_info *in,
		      struct mdw_buffer *buffers, u32 first, size_t *bytes)
{
	struct mdw_subcmd_cmdbuf desc;
	struct mdw_subcmd_cmdbuf __user *cb = u64_to_user_ptr(in->cmdbufs);

	*sc = (struct mdw_rv_msg_sc) {
		.type = in->type, .suggest_time = in->suggest_time,
		.vlm_usage = in->vlm_usage, .vlm_ctx_id = in->vlm_ctx_id,
		.vlm_force = in->vlm_force, .boost = in->boost,
		.turbo_boost = in->turbo_boost, .min_boost = in->min_boost,
		.max_boost = in->max_boost, .hse_en = in->hse_en,
		.driver_time = in->driver_time, .ip_time = in->ip_time,
		.bw = in->bw, .pack_id = in->pack_id,
		.cmdbuf_start_idx = first, .num_cmdbufs = in->num_cmdbufs,
	};
	for (int j = 0; j < in->num_cmdbufs; j++) {
		struct mdw_buffer *b = &buffers[first + j];
		struct dma_buf *buf;
		u32 align;

		if (copy_from_user(&desc, cb + j, sizeof(desc)))
			return -EFAULT;
		align = desc.align ?: 16;
		if (!is_power_of_2(align) || align > PAGE_SIZE || !desc.size ||
		    desc.direction > MDW_CB_OUT)
			return -EINVAL;
		*bytes = ALIGN(*bytes, align);
		if (*bytes + desc.size > MDW_MAX_BYTES)
			return -E2BIG;
		buf = mdw_buf_get(desc.handle);
		if (IS_ERR(buf))
			return PTR_ERR(buf);
		b->buf = buf;
		if (desc.size > buf->size)
			return -EINVAL;
		b->offset = *bytes;
		b->direction = desc.direction;
		b->size = desc.size;
		*bytes += desc.size;
	}
	return 0;
}

/*
 * The per-file lock serializes submissions through completion and copyout.
 * Keep at most one page for each of the two firmware buffers.
 */
static void *mdw_cmd_alloc(struct device *dev, struct mdw_page *page,
			   size_t size, dma_addr_t *da)
{
	if (!page || size > PAGE_SIZE)
		return dma_alloc_coherent(dev, size, da, GFP_KERNEL);
	if (!page->cpu)
		page->cpu = dma_alloc_coherent(dev, PAGE_SIZE, &page->da, GFP_KERNEL);
	else
		memset(page->cpu, 0, PAGE_SIZE);
	*da = page->da;
	return page->cpu;
}

static int mdw_execute(struct apu_file *ctx, const struct mdw_cmd_in *in,
		       struct mdw_subcmd_info *sc, struct dma_buf *exec, u64 id)
{
	struct apu *apu = ctx->apu;
	struct mdw_cache *cache = &ctx->cache;
	struct mdw_ipi_msg msg = { .id = MDW_IPI_APU_CMD };
	struct mdw_rv_msg_cmd *cmd;
	struct mdw_rv_msg_sc *subs;
	struct mdw_rv_msg_cb *cbs;
	struct mdw_cmd_exec_info *info;
	struct mdw_buffer *buffers;
	struct apu_map *map;
	bool mdla_only = true;
	u32 n = in->exec.num_subcmds, count = 0, first = 0;
	size_t adj_off, sc_off, cb_off, info_off, info_size, size, bytes = 0;
	dma_addr_t handle, payload_da;
	void *payload;
	u64 start;
	int ret;

	lockdep_assert_held(&ctx->lock);
	for (int i = 0; i < n; i++) {
		if (sc[i].type >= ARRAY_SIZE(apu->engines) ||
		    !apu->engines[sc[i].type].dev.num ||
		    sc[i].vlm_ctx_id >= MDW_MAX_SC || sc[i].pack_id >= MDW_MAX_SC ||
		    sc[i].boost > 100 || !sc[i].num_cmdbufs ||
		    sc[i].num_cmdbufs > MDW_MAX_CB - count)
			return -EINVAL;
		if (sc[i].type != APU_MDLA)
			mdla_only = false;
		/*
		 * Keep fresh firmware buffers for MVPU, including mixed
		 * graphs, across Reviser power cycles.
		 */
		if (sc[i].type == APU_MVPU)
			cache = NULL;
		count += sc[i].num_cmdbufs;
	}
	info_size = sizeof(*info) + n * sizeof(struct mdw_subcmd_exec_info);
	if (exec->size < info_size)
		return -EINVAL;
	adj_off = ALIGN(sizeof(*cmd), 16);
	sc_off = ALIGN(adj_off + n * n, 16);
	cb_off = ALIGN(sc_off + n * sizeof(*subs), 16);
	info_off = cb_off + count * sizeof(*cbs);
	size = info_off + info_size;

	buffers = kcalloc(count, sizeof(*buffers), GFP_KERNEL);
	if (!buffers)
		return -ENOMEM;
	cmd = mdw_cmd_alloc(apu->dev, cache ? &cache->cmd : NULL, size, &handle);
	if (!cmd) {
		ret = -ENOMEM;
		goto free_buffers;
	}
	*cmd = (struct mdw_rv_msg_cmd) {
		.session_id = ctx->id, .cmd_id = id,
		.pid = current->pid, .tgid = current->tgid,
		.priority = in->exec.priority, .hardlimit = in->exec.hardlimit,
		.softlimit = in->exec.softlimit, .power_save = in->exec.power_save,
		.power_plcy = in->exec.power_plcy, .power_dtime = in->exec.power_dtime,
		.app_type = in->exec.app_type,
		.num_subcmds = n, .num_cmdbufs = count,
		.adj_matrix_offset = adj_off, .subcmds_offset = sc_off,
		.cmdbuf_infos_offset = cb_off, .exec_infos_offset = info_off,
	};
	if (copy_from_user((void *)cmd + adj_off, u64_to_user_ptr(in->exec.adj_matrix), n * n)) {
		ret = -EFAULT;
		goto free_cmd;
	}
	if (!mdw_valid_graph((void *)cmd + adj_off, n)) {
		ret = -EINVAL;
		goto free_cmd;
	}

	subs = (void *)cmd + sc_off;
	cbs = (void *)cmd + cb_off;
	for (int i = 0; i < n; i++) {
		ret = mdw_subcmd(&subs[i], &sc[i], buffers, first, &bytes);
		if (ret)
			goto free_cmd;
		first += sc[i].num_cmdbufs;
	}
	payload = mdw_cmd_alloc(apu->dev, cache ? &cache->payload : NULL, bytes, &payload_da);
	if (!payload) {
		ret = -ENOMEM;
		goto free_cmd;
	}
	for (int i = 0; i < count; i++) {
		struct mdw_buffer *b = &buffers[i];

		cbs[i].device_va = payload_da + b->offset;
		cbs[i].size = b->size;
		if (b->direction == MDW_CB_OUT)
			continue;
		ret = mdw_copy(cache, b->buf, payload + b->offset, b->size, false);
		if (ret)
			goto free_payload;
	}

	list_for_each_entry(map, &ctx->mappings, node)
		if (map->sgt && (!mdla_only || !map->explicit_sync))
			dma_sync_sgtable_for_device(map->attach->dev, map->sgt, DMA_BIDIRECTIONAL);
	start = ktime_get_ns();
	msg.c.start_ts_ns = start;
	msg.c.iova = handle;
	msg.c.size = size;
	ret = apu_xfer(apu, &msg);
	if (READ_ONCE(apu->failed)) {
		/* A lost completion does not prove DMA has stopped. Keep the
		 * two allocations and attachments pinned until reboot.
		 */
		if (cache && cmd == cache->cmd.cpu)
			cache->cmd.cpu = NULL;
		if (cache && payload == cache->payload.cpu)
			cache->payload.cpu = NULL;
		goto free_buffers;
	}
	list_for_each_entry(map, &ctx->mappings, node)
		if (map->sgt && (!mdla_only || !map->explicit_sync))
			dma_sync_sgtable_for_cpu(map->attach->dev, map->sgt, DMA_BIDIRECTIONAL);
	/* The table of packed 12-byte descriptors can end on a 4-byte boundary. */
	info = (void *)cmd + info_off;
	if (!ret && get_unaligned(&info->sc_rets))
		ret = -EIO;
	put_unaligned((s64)ret, &info->ret);
	put_unaligned(div_u64(ktime_get_ns() - start, NSEC_PER_USEC), &info->total_us);
	if (mdw_copy(cache, exec, info, info_size, true) && !ret)
		ret = -EIO;
	if (ret)
		goto free_payload;
	for (int i = 0; i < count; i++) {
		struct mdw_buffer *b = &buffers[i];

		if (b->direction == MDW_CB_IN)
			continue;
		ret = mdw_copy(cache, b->buf, payload + b->offset, b->size, true);
		if (ret)
			break;
	}
free_payload:
	if (!cache || payload != cache->payload.cpu)
		dma_free_coherent(apu->dev, bytes, payload, payload_da);
free_cmd:
	if (!cache || cmd != cache->cmd.cpu)
		dma_free_coherent(apu->dev, size, cmd, handle);
free_buffers:
	for (int i = 0; i < count; i++)
		if (buffers[i].buf)
			dma_buf_put(buffers[i].buf);
	kfree(buffers);
	return ret;
}

static int mdw_cmd(struct apu_file *ctx, void __user *arg)
{
	union mdw_cmd_args req, out = {};
	struct mdw_subcmd_info *sc;
	struct dma_fence *fence;
	struct sync_file *sync;
	struct dma_buf *exec;
	int ret, fd;
	u32 n;

	if (copy_from_user(&req, arg, sizeof(req)))
		return -EFAULT;
	n = req.in.exec.num_subcmds;
	if (req.in.op != MDW_CMD_IOCTL_RUN || !n || n > MDW_MAX_SC ||
	    req.in.exec.priority >= 32)
		return -EINVAL;
	if (req.in.exec.fence <= INT_MAX) {
		fence = sync_file_get_fence(req.in.exec.fence);
		if (fence) {
			long wait = dma_fence_wait_timeout(fence, true, msecs_to_jiffies(30000));

			dma_fence_put(fence);
			if (wait <= 0)
				return wait ?: -ETIMEDOUT;
		}
	}
	exec = mdw_buf_get(req.in.exec.exec_infos);
	if (IS_ERR(exec))
		return PTR_ERR(exec);
	sc = memdup_array_user(u64_to_user_ptr(req.in.exec.subcmd_infos), n, sizeof(*sc));
	if (IS_ERR(sc)) {
		ret = PTR_ERR(sc);
		goto put_exec;
	}

	/* Submissions on this file are synchronous. Another client can run
	 * on the second MDLA core while we wait for the completion fence.
	 */
	fd = get_unused_fd_flags(O_CLOEXEC);
	if (fd < 0) {
		ret = fd;
		goto free_sc;
	}
	fence = dma_fence_get_stub();
	sync = sync_file_create(fence);
	dma_fence_put(fence);
	if (!sync) {
		ret = -ENOMEM;
		goto put_fd;
	}
	out.out.exec.id = atomic64_inc_return(&ctx->apu->job_id);
	ret = mdw_execute(ctx, &req.in, sc, exec, out.out.exec.id);
	if (!ret) {
		out.out.exec.fence = fd;
		if (copy_to_user(arg, &out, sizeof(out)))
			ret = -EFAULT;
	}
	if (!ret) {
		fd_install(fd, sync->file);
		goto free_sc;
	}
	fput(sync->file);
put_fd:
	put_unused_fd(fd);
free_sc:
	kfree(sc);
put_exec:
	dma_buf_put(exec);
	return ret;
}

static int mdw_open(struct inode *inode, struct file *file)
{
	struct apu *apu = container_of(file->private_data, struct apu, misc);
	struct apu_file *ctx;
	int ret = 0;

	if (!capable(CAP_SYS_RAWIO))
		return -EPERM;
	ctx = kzalloc_obj(*ctx);
	if (!ctx)
		return -ENOMEM;
	mutex_init(&ctx->lock);
	INIT_LIST_HEAD(&ctx->mappings);
	ctx->apu = apu;
	mutex_lock(&apu->open_lock);
	if (READ_ONCE(apu->failed))
		ret = -EIO;
	else if (!apu->ready)
		ret = mdw_discover(apu);
	if (!ret) {
		ctx->id = ++apu->session;
		file->private_data = ctx;
	}
	mutex_unlock(&apu->open_lock);
	if (ret)
		kfree(ctx);
	return ret;
}

static int mdw_release(struct inode *inode, struct file *file)
{
	struct apu_file *ctx = file->private_data;
	struct mdw_cache *cache = &ctx->cache;
	struct apu_map *map, *next;

	for (int i = 0; i < ARRAY_SIZE(cache->vmaps); i++)
		mdw_drop_vmap(&cache->vmaps[i]);
	if (cache->cmd.cpu)
		dma_free_coherent(ctx->apu->dev, PAGE_SIZE, cache->cmd.cpu, cache->cmd.da);
	if (cache->payload.cpu)
		dma_free_coherent(ctx->apu->dev, PAGE_SIZE, cache->payload.cpu, cache->payload.da);
	list_for_each_entry_safe(map, next, &ctx->mappings, node) {
		if (READ_ONCE(ctx->apu->failed) && map->sgt)
			list_del(&map->node);
		else
			mdw_unmap(map);
	}
	kfree(ctx);
	return 0;
}

static long mdw_ioctl(struct file *file, unsigned int cmd, unsigned long data)
{
	struct apu_file *ctx = file->private_data;
	void __user *arg = (void __user *)data;

	if (!capable(CAP_SYS_RAWIO))
		return -EPERM;
	guard(mutex)(&ctx->lock);
	if (READ_ONCE(ctx->apu->failed))
		return -EIO;
	switch (cmd) {
	case APU_MDW_IOCTL_HANDSHAKE:
		return mdw_handshake(ctx->apu, arg);
	case APU_MDW_IOCTL_MEM:
		return mdw_mem(ctx, arg);
	case APU_MDW_IOCTL_CMD:
		return mdw_cmd(ctx, arg);
	case APU_MDW_IOCTL_UTIL:
		return -EOPNOTSUPP;
	default:
		return -ENOTTY;
	}
}

const struct file_operations apu_fops = {
	.owner = THIS_MODULE,
	.open = mdw_open,
	.release = mdw_release,
	.unlocked_ioctl = mdw_ioctl,
	.compat_ioctl = compat_ptr_ioctl,
};
