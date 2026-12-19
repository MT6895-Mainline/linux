// SPDX-License-Identifier: GPL-2.0
/* Exercise MT6895 middleware v2. No external model or Android runtime required. */
#include <errno.h>
#include <fcntl.h>
#include <linux/mtk_apusys.h>
#include <poll.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <unistd.h>

#include "../kselftest.h"

enum { SAMPLE = 1, MDLA = 2, MVPU = 6 };

static int alloc_buf(int fd, unsigned int bytes, int high)
{
	union mdw_mem_args arg = {
		.in.op = MDW_MEM_IOCTL_ALLOC,
		.in.alloc.size = bytes,
		.in.alloc.flags = high ? F_MDW_MEM_HIGHADDR : F_MDW_MEM_32BIT,
	};

	if (ioctl(fd, APU_MDW_IOCTL_MEM, &arg))
		ksft_exit_fail_msg("allocate DMA-BUF: %m\n");
	return arg.out.alloc.handle;
}

static int map_test(int fd, int high, unsigned int bytes)
{
	int buf = alloc_buf(fd, bytes, high);
	union mdw_mem_args arg = {
		.in.op = MDW_MEM_IOCTL_MAP,
		.in.map.handle = buf,
		.in.map.size = bytes,
	};
	uint64_t addr;

	if (ioctl(fd, APU_MDW_IOCTL_MEM, &arg))
		ksft_exit_fail_msg("map DMA-BUF: %m\n");
	addr = arg.out.map.device_va;
	ksft_print_msg("%s IOVA %#llx (%u bytes)\n", high ? "data" : "code",
		       (unsigned long long)addr, bytes);
	arg.in.op = MDW_MEM_IOCTL_UNMAP;
	arg.in.unmap.handle = buf;
	if (ioctl(fd, APU_MDW_IOCTL_MEM, &arg))
		ksft_exit_fail_msg("unmap DMA-BUF: %m\n");
	close(buf);
	if (high)
		return (addr >= 0x20000000 && addr < 0x40000000) ||
		       (addr >= 0x100000000ULL && addr < 0x400000000ULL &&
			(addr < 0x106000000ULL || addr >= 0x108000000ULL));
	/* The exclusive end must fit in an MVPU protection descriptor. */
	return addr >= 0x40000000 && addr <= UINT32_MAX - bytes;
}

static int query_cores(int fd, int type)
{
	union mdw_hs_args arg = { .in.op = MDW_HS_IOCTL_OP_DEV, .in.dev.type = type };

	if (ioctl(fd, APU_MDW_IOCTL_HANDSHAKE, &arg))
		ksft_exit_fail_msg("engine %d: %m\n", type);
	ksft_print_msg("engine %d, cores %u, metadata %.*s\n", type, arg.out.dev.num,
		       MDW_DEV_META_SIZE, arg.out.dev.meta);
	return arg.out.dev.num;
}

/* Android midware/2.0/ap/dummy/mdw_dmy.c, APUSYS_DEVICE_SAMPLE.
 * The RV firmware handles this in its scheduler, independent of MDLA.
 */
static int sample_test(int fd)
{
	struct sample_req {
		char name[32];
		uint32_t algo, delay_ms;
		uint8_t done;
	};
	struct execution {
		struct mdw_cmd_exec_info cmd;
		struct mdw_subcmd_exec_info sc;
	};
	int data = alloc_buf(fd, sizeof(struct sample_req), 0);
	int result = alloc_buf(fd, sizeof(struct execution), 0);
	struct sample_req *req = mmap(NULL, 4096, PROT_READ | PROT_WRITE, MAP_SHARED, data, 0);
	struct execution *ex = mmap(NULL, 4096, PROT_READ, MAP_SHARED, result, 0);
	struct mdw_subcmd_cmdbuf cb = {
		.handle = data, .size = sizeof(*req), .direction = MDW_CB_BIDIRECTIONAL,
	};
	struct mdw_subcmd_info sc = {
		.type = SAMPLE, .num_cmdbufs = 1, .cmdbufs = (uintptr_t)&cb,
	};
	uint8_t adj = 0;
	const union mdw_cmd_args submit = {
		.in.op = MDW_CMD_IOCTL_RUN,
		.in.exec.num_subcmds = 1,
		.in.exec.subcmd_infos = (uintptr_t)&sc,
		.in.exec.adj_matrix = (uintptr_t)&adj,
		.in.exec.fence = -1,
		.in.exec.exec_infos = result,
	};
	uint64_t last_id = 0;
	int ok = 1;

	if (req == MAP_FAILED || ex == MAP_FAILED)
		ksft_exit_fail_msg("mmap: %m\n");
	/* Reuse both buffers after a rejected submission on the same file. */
	for (int i = 0; i < 3 && ok; i++) {
		union mdw_cmd_args arg = submit;
		struct pollfd pfd = { .events = POLLIN };

		if (i == 1) {
			cb.handle = UINT64_MAX;
			ok = ioctl(fd, APU_MDW_IOCTL_CMD, &arg) == -1 && errno == EBADF;
			cb.handle = data;
			continue;
		}
		*req = (struct sample_req) {
			.name = "apusys-selftest", .algo = 0x5a5a5a5a, .delay_ms = 1,
		};
		if (ioctl(fd, APU_MDW_IOCTL_CMD, &arg)) {
			ksft_print_msg("submit: %m\n");
			ok = 0;
			break;
		}
		pfd.fd = arg.out.exec.fence;
		ok = poll(&pfd, 1, 1000) == 1 && (pfd.revents & POLLIN) &&
		     !ex->cmd.ret && !ex->cmd.sc_rets && !ex->sc.ret &&
		     req->done == 1 && arg.out.exec.id > last_id;
		last_id = arg.out.exec.id;
		close(pfd.fd);
	}
	ksft_print_msg("sample done=%u cmd=%lld sc=%d bitmap=%#llx time=%llu us\n",
		       req->done, ex->cmd.ret, ex->sc.ret, ex->cmd.sc_rets, ex->cmd.total_us);
	munmap(req, 4096);
	munmap(ex, 4096);
	close(result);
	close(data);
	return ok;
}

/* Run on an otherwise idle device. Other clients may keep the APU busy. */
static long vlm_bytes(void)
{
	long bytes;
	FILE *f = fopen("/sys/kernel/debug/mt6895-apu-vlm-bytes", "r");

	if (!f)
		return -1;
	if (fscanf(f, "%ld", &bytes) != 1)
		bytes = -1;
	fclose(f);
	return bytes;
}

static int wait_reclaim(void)
{
	/* The first firmware idle after cold boot can take 30 seconds. */
	for (int i = 0; i < 600; i++) {
		if (vlm_bytes() == 0)
			return 1;
		usleep(100000);
	}
	return 0;
}

int main(int argc, char **argv)
{
	union mdw_hs_args hs = { .in.op = MDW_HS_IOCTL_OP_BASIC };
	union mdw_cmd_args cmd = {};
	int idle = argc == 2 && !strcmp(argv[1], "--idle");
	int fd;

	ksft_print_header();
	if (idle && vlm_bytes() != 0)
		ksft_exit_skip("requires debugfs and an idle APU with no backing pages\n");
	fd = open("/dev/apusys", O_RDWR | O_CLOEXEC);
	if (fd < 0 && (errno == ENOENT || errno == EPERM || errno == EACCES))
		ksft_exit_skip("requires /dev/apusys and CAP_SYS_RAWIO\n");
	if (fd < 0)
		ksft_exit_fail_msg("open /dev/apusys: %m\n");
	ksft_set_plan(idle ? 12 : 7);
	if (ioctl(fd, APU_MDW_IOCTL_HANDSHAKE, &hs))
		ksft_exit_fail_msg("firmware handshake: %m\n");
	ksft_print_msg("API %llu engines %#llx memory %#llx\n", hs.out.basic.version,
		       hs.out.basic.dev_bitmask, hs.out.basic.mem_bitmask);
	ksft_test_result(hs.out.basic.version == 2 &&
			 hs.out.basic.meta_size == MDW_DEV_META_SIZE, "middleware ABI\n");
	ksft_test_result(query_cores(fd, MDLA) == 2, "two MDLA cores\n");
	ksft_test_result(query_cores(fd, MVPU) == 1, "one MVPU core\n");
	ksft_test_result(map_test(fd, 0, getpagesize()) && map_test(fd, 0, 65536),
			 "code domain DMA-BUF and 32-bit exclusive end\n");
	ksft_test_result(map_test(fd, 1, 65536), "data domain DMA-BUF\n");
	ksft_test_result(ioctl(fd, APU_MDW_IOCTL_CMD, &cmd) == -1 && errno == EINVAL,
			 "empty command rejected\n");
	if (idle)
		ksft_test_result(vlm_bytes() == 0, "discovery and mapping use no VLM pages\n");
	if ((hs.out.basic.dev_bitmask & (1ULL << SAMPLE)) && query_cores(fd, SAMPLE))
		ksft_test_result(sample_test(fd), "RV sample command and fence\n");
	else
		ksft_test_result_skip("sample device unavailable\n");
	if (idle) {
		ksft_test_result(vlm_bytes() == 180 * 1024 * 1024, "VLM backed for job\n");
		ksft_test_result(wait_reclaim(), "reclaimed with device still open\n");
		ksft_test_result(sample_test(fd) && vlm_bytes() == 180 * 1024 * 1024,
				 "resubmit on the same descriptor after reclaim\n");
	}
	close(fd);
	if (idle)
		ksft_test_result(wait_reclaim(), "reclaimed after close\n");
	ksft_finished();
}
