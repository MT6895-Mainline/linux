MT6895 APUSYS on Xiaomi Rubens
=============================

The driver uses the secure RV firmware loaded by LK. The protocol is based
on MediaTek's apusys_rv/2.0, power/3.0, reviser/2.0 and midware/2.0 from
xiaomi-mt6895-devs/android_kernel_xiaomi_mt6895 at c098fe791c54. The Linux
port uses the firmware's IPI channels directly.

Enable CONFIG_MTK_APUSYS_MT6895 and boot with the Rubens DTB. The platform
driver binds to the code and data DMA domains. Opening /dev/apusys starts
the remote processor. Firmware retains its DMA addresses during deep idle,
so the module stays loaded after a successful boot. The firmware control
buffers, log and MVPU preemption buffers use about 1.7 MiB in total.

Reviser uses fifteen 12 MiB windows. The driver reserves the device
address range at probe. Opening the device, querying capabilities and
mapping DMA-BUFs do not allocate the 180 MiB of physical backing pages.
The first job maps zeroed pages. One second after firmware confirms
power-down, the driver unmaps and frees the pages if the APU is still
idle, even with open file descriptors. A new job restores the mappings
at the same addresses before wakeup. This adds allocation latency to
the first submission after reclaim.

The interface accepts raw device commands and requires CAP_SYS_RAWIO.
Use only trusted clients and command buffers. The supported subset of the
Android v2 ABI in linux/mtk_apusys.h includes discovery, main-memory
DMA-BUF allocation, mapping, unmapping and command submission. Use close()
to release buffer descriptors. The command ioctl waits for completion and
returns a signaled sync_file on success. Independent opens can submit in
parallel. System SRAM allocation, protected MVPU sessions, Android HAL
services and the optional utility ioctl are outside this interface.

DMA-BUF synchronization and command reuse
------------------------------------------

Bracket every CPU access to an imported DMA-BUF with DMA_BUF_IOCTL_SYNC
START and END using the appropriate READ or WRITE flags. Finish writing
the input before submitting the job and wait for completion before
reading the output. The MT6895 mtk_mm alias of the system heap performs
cache maintenance on these calls. For MDLA-only jobs the driver avoids
synchronizing these mappings again at submission and completion. MDW
allocations and other imports retain both passes for legacy clients.

Each open file can retain two coherent pages for small firmware messages
and payloads, and up to four single-page command or result DMA-BUF
mappings. The driver clears reused pages and copies fresh data for every
job. Large buffers are transient. Graphs containing MVPU use fresh
firmware allocations and full synchronization. Close the file to release
its cache after normal completion.

Linux selftest
--------------

Build with the exported headers of this tree. Run the resulting apusys
binary as root on the phone. The seven TAP tests check discovery, MDLA and
MVPU counts, the 32-bit code domain and 34-bit data domain, rejection of
empty commands and a firmware sample task with a completion fence. The
sample reuses its command and result buffers across two jobs with an
invalid buffer handle in between. It exercises the scheduler's test
service independently of MDLA.

The code-domain check maps both one page and 64 KiB. The exclusive end
of each range must fit in 32 bits. On MT6895, a 4 KiB mapping at
0xfffff000 can be omitted from the MVPU protection table. Accessing it
then triggers engine IPI 14 event 1/0 and a failed subcommand. Reloading
the module can make this address available to the allocator. A normal
run may miss the boundary, so also compare OpenCL results with a CPU
reference when testing changes to the DMA limit.

Run apusys --idle as root with debugfs mounted and no other clients
submitting jobs. The extended test checks the backing size after discovery
and submission, waits for reclaim with the descriptor open, submits again
on that descriptor and verifies reclaim after close. The initial firmware
idle can take about 30 seconds. Read the current number of backed bytes
from /sys/kernel/debug/mt6895-apu-vlm-bytes.

MDLA convolution
----------------

The optional mdla-test.c launcher uses the phone's own Android test
library. Build it separately with an ARM64 Android NDK compiler::

    aarch64-linux-android31-clang -O2 mdla-test.c -ldl -o mdla-test

In a temporary copy of the Rubens bionic runtime, place the executable in
vendor/bin. Use the matching device images to supply these libraries,
which are not redistributed here.

* vendor/lib64/libapu_mdw.so
* vendor/lib64/mt6895/libmdla_ut.so, installed as vendor/lib64/libmdla_ut.so
* system/lib64/libdmabufheap.so

With proc and dev available in the temporary root, run the convolution
from the host as root::

    chroot "$runtime" /vendor/bin/mdla-test -f Test -l 60 -d 5

Look for conv2d_uint8, a successful comparison against the reference
output and a zero exit status. Run several instances together to exercise
both cores. The firmware chooses a core for each job.

Diagnostics
-----------

Inspect dmesg for the firmware version and engine counts. The raw 1 MiB
firmware log is available to root in debugfs at mt6895-apu-log. It mixes
binary records and text. During deep idle the runtime status of both
19010000.iommu and 19015000.iommu should become suspended. The first idle
transition may take tens of seconds. A watchdog or lost response stops
further submissions. Reboot to reinitialize the firmware and reclaim any
DMA buffers retained after a fault.

Rubens validation
-----------------

On the K50 with MT6895 firmware 181a72740919, the driver reported
Reviser 0x200, engine mask 0x56 and memory mask 0x36. The Linux test and
a build using the Android mdw_ioctl.h both passed all seven checks.
Four independent clients ran 60 conv2d_uint8 iterations each. Both MDLA
cores were scheduled and all output comparisons passed. A further 12
iterations at 250 ms intervals exercised deep-idle wakeup. Six more
iterations at 1750 ms intervals exercised wakeup after reclaim. Both
M4Us returned to runtime suspend and the watchdog count stayed at zero.
The extended test passed all twelve checks and reported zero VLM backing
bytes after idle.

The firmware log recorded one RCX DEVAPC NoC write violation at
0x1903d000 during cold initialization. It did not recur on those warm
wakes. The cause is unresolved. Only MVPU discovery was exercised.
