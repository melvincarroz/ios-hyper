/*
 * SoCCP (System On Chip Control Processor) GLINK & PMIC battery manager probe for SM8850 (popsicle).
 * Opt-in via boot-arg:
 *   soccp=1 : probe SMEM partition (0, 19), attach to GLINK (PMIC_RTR_SOCCP_APPS), poll battmgr
 *   soccp=2 : same as soccp=1, plus dump all battery / USB / WLS property indices once to the log
 *
 * Hardware parameters from popsicle's Android device tree:
 *   - smem_region: 0x81d00000 (2 MiB), remote-pid: 19 (0x13)
 *   - qcom,ipcc@1106000: client 13 (0xd), signal 0 = GLINK, signal 2 = SMP2P
 *   - qcom,smp2p-soccp: qcom,smem = <617 616> (theirs 0x269, ours 0x268)
 *   - glink-edge: items 478/479/480, channel "PMIC_RTR_SOCCP_APPS"
 */
#include <kern/clock.h>
#include <kern/kalloc.h>
#include <kern/locks.h>
#include <kern/sched_prim.h>
#include <kern/thread.h>
#include <libkern/libkern.h>
#include <mach/mach_types.h>
#include <mach/vm_param.h>
#include <os/atomic_private.h>
#include <pexpert/pexpert.h>
#include <vm/memory_types.h>
#include <sys/board/input.h>
#include <stdarg.h>
#include <sys/sysctl.h>
#include <sys/systm.h>

#include "board.h"
#include "glink_queue.h"
#include "log.h"
#include "usbcdc/include/QcomXnuUsbDebug.h"

HAKIOS_DEFINE_SAY(ml_get_interrupts_enabled())

extern vm_offset_t ml_io_map(vm_offset_t phys_addr, vm_size_t size);
extern vm_offset_t ml_io_map_unmappable(vm_offset_t phys_addr, vm_size_t size, unsigned int flags);
extern kern_return_t thread_terminate(thread_t thread);

#define SMEM_PHYS               0x81d00000UL
#define SMEM_SIZE               0x00200000u
#define SMEM_US                 0
#define SMEM_SOCCP              19
#define SMEM_GLOBAL             0xfffe
#define SMEM_CANARY             0xa5a5

#define IPCC_PHYS               0x01106000UL
#define IPCC_SIZE               0x1000UL
#define IPCC_SEND               0x0c
#define IPCC_SOCCP              13u
#define IPCC_GLINK              0u

#define ITEM_SMP2P_OURS         616
#define ITEM_SMP2P_THEIRS       617
#define ITEM_GLINK_DESCRIPTOR   478
#define ITEM_GLINK_OUR_QUEUE    479
#define ITEM_GLINK_THEIR_QUEUE  480

#define BATTMGR_OWNER           32778
#define PMIC_GLINK_OWNER_USBC   32779   /* 0x800b: UCSI / USBC on SoCCP */
#define BATTMGR_REQUEST         1
#define BATTMGR_NOTICE          2
#define BATTMGR_GET_PRESENT_OP  0x00    /* 16B req -> 16B resp */
#define BATTMGR_GET_STATUS_OP   0x01    /* 16B req -> 40B resp (SOC/I/V/T) */
#define BATTMGR_GET_INFO_OP     0x09    /* 16B req -> 736B resp (full_cap at +20) */
#define BATTMGR_BATTERY_GET     0x30
#define BATTMGR_USB_GET         0x32
#define BATTMGR_USB_SET         0x33
#define BATTMGR_WLS_GET         0x34
#define BATTMGR_INIT_OP         0x47    /* 12B req */

#define USBC_UCSI_READ_OP       0x11    /* 64B req -> 64B resp */
#define USBC_UCSI_WRITE_OP      0x12    /* 64B req -> 16B resp */
#define USBC_STATUS_READ_OP     0x14    /* 48B req -> 48B resp */
#define USBC_STATUS_WRITE_OP    0x15    /* 20B req -> 16B resp */

#define BATT_STATUS             0
#define BATT_HEALTH             1
#define BATT_PRESENT            2
#define BATT_CAPACITY           4
#define BATT_VOLT_NOW           7
#define BATT_CURR_NOW           9
#define BATT_TEMP               13
#define BATT_CHG_COUNTER        15
#define BATT_CYCLE_COUNT        16
#define BATT_CHG_FULL_DESIGN    17
#define BATT_CHG_FULL           18
#define BATT_TYPEC_CC_ORIENT    31

#define USB_ONLINE              0
#define USB_VOLT_NOW            1
#define USB_VOLT_MAX            2
#define USB_CURR_NOW            3
#define USB_CURR_MAX            4
#define USB_INPUT_CURR_LIMIT    5
#define USB_TYPE                6
#define USB_ADAP_TYPE           7
#define USB_TEMP                10
#define USB_REAL_TYPE           11
#define USB_TYPEC_COMPLIANT     12
#define USB_SCOPE               13

#define WLS_ONLINE              0
#define WLS_VOLT_NOW            1
#define WLS_CURR_NOW            3
#define WLS_TYPE                5

#define SOCCP_POLL_SECONDS      10
#define SOCCP_DEFAULT_ICL_MA    3000    /* boot-arg soccp_icl=MA (0: read-only, default 3000 mA with VBUS sag guard) */
#define SOCCP_PC_USB_ICL_MA     500     /* safe USB SDP/PC host limit so laptop USB hubs never trip OCP */
#define SOCCP_DEFAULT_FCC_MA    4000    /* boot-arg soccp_fcc=MA (popsicle-hyperos.dtb mca_buckchg_jeita max 4000 mA for 13-48 C) */

static volatile uint32_t soccp_pc_usb_active;
static volatile uint32_t soccp_wls_active;
static volatile uint32_t soccp_pd_dcp_active;

bool hakios_soccp_wls_active(void);
bool
hakios_soccp_wls_active(void)
{
	return __atomic_load_n(&soccp_wls_active, __ATOMIC_ACQUIRE) != 0u;
}

static bool
soccp_usb_host_connected(void)
{
	return qcom_usb_mux_active() != 0 || qcom_usb_data_ready() != 0 || qcom_usb_mtp_active() != 0;
}

static bool
soccp_is_pc_usb_host(bool ok_chg_type, uint32_t chg_type, bool ok_pd_type, uint32_t pd_type)
{
	/* Explicit SDP (chg_type == 1) is always a computer USB host port. */
	if (ok_chg_type && chg_type == 1u) {
		return true;
	}
	/*
	 * Explicit DCP (chg_type == 3) with negotiated USB-PD (pd_type == 10 fixed PD or 11 PPS)
	 * is a dedicated wall charger; exempt it from stale DWC3 software VBUS/mux flags.
	 */
	if (ok_chg_type && ok_pd_type && chg_type == 3u && (pd_type == 10u || pd_type == 11u)) {
		return false;
	}
	if (soccp_usb_host_connected()) {
		return true;
	}
	/*
	 * Only apply the BC1.2/PD heuristic when both MCA reads succeeded: if either
	 * read fails its variable stays 0, which must not falsely throttle a wall
	 * charger to 500 mA.
	 */
	if (ok_chg_type && ok_pd_type && pd_type == 0u && chg_type <= 2u) {
		return true;
	}
	return false;
}

struct smem_table_entry {
	uint32_t offset, size, flags;
	uint16_t host0, host1;
	uint32_t cacheline, reserved[7];
};
struct smem_table {
	uint8_t magic[4];
	uint32_t version, count, reserved[5];
};
struct smem_partition {
	uint8_t magic[4];
	uint16_t host0, host1;
	uint32_t size, free_uncached, free_cached, reserved[3];
};
struct smem_entry {
	uint16_t canary, item;
	uint32_t size;
	uint16_t padding_data, padding_header;
	uint32_t reserved;
};
struct smem_item {
	uint32_t item, offset, size;
};

struct smp2p {
	uint32_t magic;
	uint32_t version;
	uint16_t local, remote, total, valid;
	uint32_t flags;
	struct {
		char name[16];
		uint32_t value;
	} entry[16];
};
#define SMP2P_MAGIC             0x504d5324

struct battmgr_message {
	uint32_t owner, type, opcode;
	uint32_t words[3];
};

static const volatile uint8_t *smem;
static vm_offset_t ipcc_base;
static uint32_t soccp_mode;

static LCK_GRP_DECLARE(soccp_lock_group, "hakios-soccp");
static LCK_MTX_DECLARE(glink_lock, &soccp_lock_group);
static LCK_MTX_DECLARE(battmgr_lock, &soccp_lock_group);

static inline void
settle(void)
{
	__asm__ volatile ("dsb sy");
}

static inline uint32_t
rd32(vm_offset_t addr)
{
	uint32_t v;

	__asm__ volatile ("ldr %w0, [%1]" : "=r" (v) : "r" (addr) : "memory");
	return v;
}

static inline void
wr32(vm_offset_t addr, uint32_t v)
{
	__asm__ volatile ("str %w0, [%1]" : : "r" (v), "r" (addr) : "memory");
}

static bool
smem_peek(uint64_t offset, void *to, uint32_t size)
{
	uint32_t i = 0;

	if (smem == NULL) {
		smem = (const volatile uint8_t *)ml_io_map_unmappable(SMEM_PHYS, SMEM_SIZE, VM_WIMG_WCOMB);
		if (smem == NULL) {
			return false;
		}
	}
	if (offset + size > SMEM_SIZE) {
		return false;
	}
	if (((offset | (uintptr_t)to) & 3) == 0) {
		for (; i + 4 <= size; i += 4) {
			uint32_t word = *(const volatile uint32_t *)(const volatile void *)(smem + offset + i);

			memcpy((uint8_t *)to + i, &word, sizeof(word));
		}
	}
	for (; i < size; i++) {
		((uint8_t *)to)[i] = smem[offset + i];
	}
	return true;
}

static uint32_t
smem_word(uint32_t offset)
{
	return rd32((vm_offset_t)smem + offset);
}

static void
smem_poke(uint32_t offset, uint32_t value)
{
	wr32((vm_offset_t)smem + offset, value);
}

static uint32_t
smem_partition(uint16_t one, uint16_t other, uint32_t *cacheline, uint32_t *size)
{
	struct smem_table table;
	struct smem_table_entry entry;
	struct smem_partition header;

	if (!smem_peek(SMEM_SIZE - 0x1000, &table, sizeof(table)) || memcmp(table.magic, "$TOC", 4) != 0 ||
	    table.version != 1 || table.count > 64) {
		return 0;
	}
	for (uint32_t i = 0; i < table.count; i++) {
		if (!smem_peek(SMEM_SIZE - 0x1000 + sizeof(table) + i * sizeof(entry), &entry, sizeof(entry)) ||
		    entry.offset == 0 || entry.size == 0) {
			continue;
		}
		if (!((entry.host0 == one && entry.host1 == other) || (entry.host0 == other && entry.host1 == one))) {
			continue;
		}
		if ((uint64_t)entry.offset + entry.size > SMEM_SIZE - 0x1000 ||
		    !smem_peek(entry.offset, &header, sizeof(header)) || memcmp(header.magic, "$PRT", 4) != 0 ||
		    header.size != entry.size) {
			return 0;
		}
		*cacheline = entry.cacheline;
		*size = entry.size;
		return entry.offset;
	}
	return 0;
}

static unsigned
smem_items(uint32_t partition, uint32_t cacheline, struct smem_item *found, unsigned max)
{
	struct smem_partition header;
	struct smem_entry entry;
	uint32_t at, step_back;
	unsigned count = 0;

	if (partition == 0 || !smem_peek(partition, &header, sizeof(header)) || header.free_uncached > header.size ||
	    header.free_cached > header.size) {
		return 0;
	}
	for (at = sizeof(header); at + sizeof(entry) <= header.free_uncached;) {
		if (!smem_peek(partition + at, &entry, sizeof(entry)) || entry.canary != SMEM_CANARY ||
		    entry.size > header.size) {
			break;
		}
		if (count < max) {
			found[count].item = entry.item;
			found[count].offset = partition + at + sizeof(entry) + entry.padding_header;
			found[count].size = entry.size - entry.padding_data;
		}
		count++;
		at += sizeof(entry) + entry.padding_header + entry.size;
	}
	if (cacheline == 0 || (cacheline & (cacheline - 1))) {
		return count;
	}
	step_back = ((uint32_t)sizeof(entry) + cacheline - 1) & ~(cacheline - 1);
	for (at = header.size - step_back; at > header.free_cached && at < header.size;) {
		if (!smem_peek(partition + at, &entry, sizeof(entry)) || entry.canary != SMEM_CANARY ||
		    entry.size > at) {
			break;
		}
		if (count < max) {
			found[count].item = entry.item;
			found[count].offset = partition + at - entry.size;
			found[count].size = entry.size - entry.padding_data;
		}
		count++;
		if (entry.size + step_back > at) {
			break;
		}
		at -= entry.size + step_back;
	}
	return count;
}

static uint32_t
smem_item(uint32_t item, uint32_t *size)
{
	static struct smem_item found[256];
	static const uint16_t hosts[2][2] = { { SMEM_US, SMEM_SOCCP }, { SMEM_GLOBAL, SMEM_GLOBAL } };

	for (unsigned h = 0; h < 2; h++) {
		uint32_t cacheline = 0, partition_size = 0;
		uint32_t partition = smem_partition(hosts[h][0], hosts[h][1], &cacheline, &partition_size);
		unsigned count = smem_items(partition, cacheline, found, 256);

		for (unsigned i = 0; i < count && i < 256; i++) {
			if (found[i].item == item) {
				*size = found[i].size;
				return found[i].offset;
			}
		}
	}
	return 0;
}

static void
soccp_probe_smem(void)
{
	static struct smem_item found[256];
	struct smem_partition header;
	uint32_t cacheline = 0, size = 0;
	uint32_t partition = smem_partition(SMEM_US, SMEM_SOCCP, &cacheline, &size);
	struct smp2p words;
	uint32_t smp_size = 0, smp_at;

	if (partition == 0 || !smem_peek(partition, &header, sizeof(header))) {
		say("soccp: no SMEM partition for (0, %d)\n", SMEM_SOCCP);
		return;
	}
	unsigned count = smem_items(partition, cacheline, found, 256);
	say("soccp: SMEM partition (0, %d) at %#lx, %#x bytes (%u items)\n", SMEM_SOCCP,
	    SMEM_PHYS + partition, size, count);
	for (unsigned i = 0; i < count && i < 256; i++) {
		say("soccp:   item %u (%u bytes)\n", found[i].item, found[i].size);
	}
	smp_at = smem_item(ITEM_SMP2P_THEIRS, &smp_size);
	if (smp_at != 0 && smp_size >= sizeof(words) && smem_peek(smp_at, &words, sizeof(words)) &&
	    words.magic == SMP2P_MAGIC) {
		for (unsigned i = 0; i < words.valid && i < 16; i++) {
			say("soccp: SMP2P[%u]: %.16s = %#x\n", i, words.entry[i].name, words.entry[i].value);
		}
	} else {
		say("soccp: SMP2P item %u not ready (at %#x, size %u)\n", ITEM_SMP2P_THEIRS, smp_at, smp_size);
	}
}

/* ---- GLINK over SMEM (PMIC_RTR_SOCCP_APPS) ---------------------------------------------------------- */

static struct {
	uint32_t descriptor, ours, ours_size, theirs, theirs_size;
	bool up, broken, agreed;
	uint32_t features;
	struct {
		const char *name;
		uint32_t ours, theirs;
		bool asked, acknowledged, open;
		struct {
			uint32_t id, size;
			bool there, in_use;
		} their_intents[32];
		struct {
			uint32_t size, fill;
			uint8_t *data;
		} our_intents[16];
		uint32_t our_intent_count;
	} pmic;
} glink = {
	.pmic = { .name = "PMIC_RTR_SOCCP_APPS", .ours = 1 },
};

static struct {
	volatile uint32_t answers, notices;
	uint32_t owner, opcode, property, value, result, length;
	uint8_t rx_buf[1056];
} battmgr;

static bool
glink_find(void)
{
	uint32_t size = 0;

	glink.descriptor = smem_item(ITEM_GLINK_DESCRIPTOR, &size);
	if (glink.descriptor == 0 || size != GLINK_DESCRIPTOR_SIZE) {
		say("soccp: GLINK descriptor (item %u) missing (at %#x, size %u)\n",
		    ITEM_GLINK_DESCRIPTOR, glink.descriptor, size);
		return false;
	}
	glink.ours = smem_item(ITEM_GLINK_OUR_QUEUE, &glink.ours_size);
	glink.theirs = smem_item(ITEM_GLINK_THEIR_QUEUE, &glink.theirs_size);
	if (glink.ours == 0 || glink.theirs == 0 || !glink_queues_usable(glink.ours_size, glink.theirs_size)) {
		say("soccp: GLINK queues unusable (ours %#x/%u, theirs %#x/%u)\n",
		    glink.ours, glink.ours_size, glink.theirs, glink.theirs_size);
		return false;
	}
	say("soccp: GLINK queues ready: ours %u B (tail %#x head %#x), theirs %u B (tail %#x head %#x)\n",
	    glink.ours_size, smem_word(glink.descriptor + GLINK_OUR_TAIL), smem_word(glink.descriptor + GLINK_OUR_HEAD),
	    glink.theirs_size, smem_word(glink.descriptor + GLINK_THEIR_TAIL), smem_word(glink.descriptor + GLINK_THEIR_HEAD));
	return true;
}

static bool
glink_put(const void *first, uint32_t first_length, const void *second, uint32_t second_length)
{
	volatile uint8_t *queue = (volatile uint8_t *)(uintptr_t)smem + glink.ours;
	uint32_t head = smem_word(glink.descriptor + GLINK_OUR_HEAD);
	uint32_t tail = smem_word(glink.descriptor + GLINK_OUR_TAIL);
	uint32_t length = first_length + second_length;
	uint32_t padded = (length + 7) & ~7u;

	if (!glink.up || glink_queue_room(head, tail, glink.ours_size) < padded) {
		return false;
	}
	(void)glink_queue_put(queue, glink.ours_size, head, first, first_length, second, second_length);
	settle();
	smem_poke(glink.descriptor + GLINK_OUR_HEAD, glink_queue_after(head, padded, glink.ours_size));
	settle();
	wr32(ipcc_base + IPCC_SEND, (IPCC_SOCCP << 16) | IPCC_GLINK);
	return true;
}

static void
glink_say(unsigned command, uint32_t param1, uint32_t param2, const void *more, uint32_t more_length)
{
	struct glink_message message = { .command = (uint16_t)command, .param1 = (uint16_t)param1, .param2 = param2 };

	if (!glink_put(&message, sizeof(message), more, more_length)) {
		say("soccp: glink: > cmd %u failed (queue full)\n", command);
	}
}

static bool
glink_offer(uint32_t size)
{
	uint32_t i = glink.pmic.our_intent_count;
	uint32_t words[2] = { size, i + 1 };

	if (i >= sizeof(glink.pmic.our_intents) / sizeof(glink.pmic.our_intents[0])) {
		return false;
	}
	if (glink.pmic.our_intents[i].data == NULL) {
		glink.pmic.our_intents[i].data = kalloc_data(size, Z_WAITOK | Z_ZERO);
	}
	if (glink.pmic.our_intents[i].data == NULL) {
		return false;
	}
	glink.pmic.our_intents[i].size = size;
	glink.pmic.our_intents[i].fill = 0;
	glink.pmic.our_intent_count++;
	glink_say(GLINK_INTENT, glink.pmic.ours, 1, words, sizeof(words));
	return true;
}

static void
battmgr_input(const uint8_t *data, uint32_t length)
{
	uint32_t hdr[6] = { 0 };
	uint32_t copy_len = length < sizeof(battmgr.rx_buf) ? length : sizeof(battmgr.rx_buf);

	if (length < 12) {
		return;
	}
	memcpy(hdr, data, length < sizeof(hdr) ? length : sizeof(hdr));
	if (hdr[1] == BATTMGR_NOTICE) {
		if (battmgr.notices++ < 16) {
			say("soccp: notice owner %#x opcode %#x (%#x %#x %#x)\n",
			    hdr[0], hdr[2], hdr[3], hdr[4], hdr[5]);
		}
		return;
	}
	lck_mtx_lock(&battmgr_lock);
	memcpy(battmgr.rx_buf, data, copy_len);
	battmgr.owner = hdr[0];
	battmgr.opcode = hdr[2];
	battmgr.property = hdr[3];
	battmgr.value = hdr[4];
	battmgr.result = hdr[5];
	battmgr.length = length;
	os_atomic_inc(&battmgr.answers, release);
	lck_mtx_unlock(&battmgr_lock);
}

static void
glink_pump(void)
{
	struct glink_message message;
	uint32_t words[4];
	char name[40];

	while (glink.up && !glink.broken) {
		uint32_t head = smem_word(glink.descriptor + GLINK_THEIR_HEAD);
		uint32_t tail = smem_word(glink.descriptor + GLINK_THEIR_TAIL);
		uint32_t waiting = glink_queue_unread(head, tail, glink.theirs_size);
		uint32_t length;

		if (waiting < sizeof(message)) {
			return;
		}
		glink_queue_peek(smem + glink.theirs, glink.theirs_size, tail, 0, &message, sizeof(message));
		if (message.command == GLINK_DATA || message.command == GLINK_DATA_MORE) {
			if (waiting < 16) {
				return;
			}
			glink_queue_peek(smem + glink.theirs, glink.theirs_size, tail, 8, words, 8);
			length = (uint32_t)glink_message_length(&message, words[0]);
		} else {
			length = (uint32_t)glink_message_length(&message, 0);
		}
		if (length > glink.theirs_size - 8) {
			say("soccp: glink: invalid rx length %u\n", length);
			glink.broken = true;
			return;
		}
		if (waiting < length) {
			return;
		}
		switch (message.command) {
		case GLINK_VERSION:
			if (message.param1 == GLINK_VERSION_1) {
				glink.features &= message.param2;
			}
			smem_poke(glink.descriptor + GLINK_THEIR_TAIL,
			    glink_queue_after(tail, length, glink.theirs_size));
			glink_say(GLINK_VERSION_ACK, GLINK_VERSION_1, glink.features, NULL, 0);
			break;
		case GLINK_VERSION_ACK:
			smem_poke(glink.descriptor + GLINK_THEIR_TAIL,
			    glink_queue_after(tail, length, glink.theirs_size));
			if (message.param1 == GLINK_VERSION_1 && message.param2 == glink.features) {
				glink.agreed = true;
			} else if (message.param1 != 0) {
				glink.features &= message.param2;
				glink_say(GLINK_VERSION, GLINK_VERSION_1, glink.features, NULL, 0);
			}
			break;
		case GLINK_OPEN:
			bzero(name, sizeof(name));
			glink_queue_peek(smem + glink.theirs, glink.theirs_size, tail, sizeof(message), name,
			    message.param2 < sizeof(name) - 1 ? message.param2 : sizeof(name) - 1);
			smem_poke(glink.descriptor + GLINK_THEIR_TAIL,
			    glink_queue_after(tail, length, glink.theirs_size));
			if (strcmp(name, glink.pmic.name) == 0) {
				say("soccp: glink: SoCCP opened \"%s\" (theirs %u)\n", name, message.param1);
				glink.pmic.theirs = message.param1;
				glink_say(GLINK_OPEN_ACK, glink.pmic.theirs, 0, NULL, 0);
				if (!glink.pmic.asked) {
					uint32_t sz = (uint32_t)strlen(glink.pmic.name) + 1;

					bzero(name, sizeof(name));
					strlcpy(name, glink.pmic.name, sizeof(name));
					glink_say(GLINK_OPEN, glink.pmic.ours, sz, name, (sz + 7) & ~7u);
					glink.pmic.asked = true;
				}
			} else {
				say("soccp: glink: SoCCP opened \"%s\" (ignored)\n", name);
			}
			break;
		case GLINK_OPEN_ACK:
			smem_poke(glink.descriptor + GLINK_THEIR_TAIL,
			    glink_queue_after(tail, length, glink.theirs_size));
			if (message.param1 == glink.pmic.ours) {
				glink.pmic.acknowledged = true;
			}
			break;
		case GLINK_INTENT:
			for (uint32_t i = 0; message.param1 == glink.pmic.theirs && i < message.param2; i++) {
				glink_queue_peek(smem + glink.theirs, glink.theirs_size, tail, 8 + 8 * i, words, 8);
				for (unsigned n = 0; n < 32; n++) {
					if (!glink.pmic.their_intents[n].there ||
					    glink.pmic.their_intents[n].id == words[1]) {
						glink.pmic.their_intents[n].there = true;
						glink.pmic.their_intents[n].in_use = false;
						glink.pmic.their_intents[n].size = words[0];
						glink.pmic.their_intents[n].id = words[1];
						break;
					}
				}
			}
			smem_poke(glink.descriptor + GLINK_THEIR_TAIL,
			    glink_queue_after(tail, length, glink.theirs_size));
			break;
		case GLINK_DONE:
		case GLINK_DONE_REUSE:
			for (unsigned n = 0; message.param1 == glink.pmic.theirs && n < 32; n++) {
				if (glink.pmic.their_intents[n].there &&
				    glink.pmic.their_intents[n].id == message.param2) {
					glink.pmic.their_intents[n].in_use = false;
					glink.pmic.their_intents[n].there = (message.command == GLINK_DONE_REUSE);
				}
			}
			smem_poke(glink.descriptor + GLINK_THEIR_TAIL,
			    glink_queue_after(tail, length, glink.theirs_size));
			break;
		case GLINK_DATA:
		case GLINK_DATA_MORE: {
			uint32_t intent = message.param2 - 1;

			if (message.param1 == glink.pmic.theirs && intent < glink.pmic.our_intent_count &&
			    words[0] <= glink.pmic.our_intents[intent].size - glink.pmic.our_intents[intent].fill) {
				glink_queue_peek(smem + glink.theirs, glink.theirs_size, tail, 16,
				    glink.pmic.our_intents[intent].data + glink.pmic.our_intents[intent].fill,
				    words[0]);
				glink.pmic.our_intents[intent].fill += words[0];
			}
			smem_poke(glink.descriptor + GLINK_THEIR_TAIL,
			    glink_queue_after(tail, length, glink.theirs_size));
			if (message.param1 == glink.pmic.theirs && intent < glink.pmic.our_intent_count &&
			    words[1] == 0) {
				battmgr_input(glink.pmic.our_intents[intent].data,
				    glink.pmic.our_intents[intent].fill);
				glink.pmic.our_intents[intent].fill = 0;
				glink_say(GLINK_DONE_REUSE, glink.pmic.ours, message.param2, NULL, 0);
			}
			break;
		}
		case GLINK_READ_NOTIFY:
			smem_poke(glink.descriptor + GLINK_THEIR_TAIL,
			    glink_queue_after(tail, length, glink.theirs_size));
			wr32(ipcc_base + IPCC_SEND, (IPCC_SOCCP << 16) | IPCC_GLINK);
			break;
		case GLINK_CLOSE:
			smem_poke(glink.descriptor + GLINK_THEIR_TAIL,
			    glink_queue_after(tail, length, glink.theirs_size));
			glink_say(GLINK_CLOSE_ACK, message.param1, 0, NULL, 0);
			if (message.param1 == glink.pmic.theirs) {
				glink.pmic.open = false;
				glink.pmic.theirs = 0;
			}
			break;
		default:
			smem_poke(glink.descriptor + GLINK_THEIR_TAIL,
			    glink_queue_after(tail, length, glink.theirs_size));
			break;
		}
		if (glink.pmic.theirs != 0 && glink.pmic.acknowledged && !glink.pmic.open) {
			glink.pmic.open = true;
			say("soccp: glink: \"%s\" open both ways; offering intents\n", glink.pmic.name);
			for (unsigned n = 0; n < 6; n++) {
				glink_offer(0x200);
			}
			for (unsigned n = 0; n < 2; n++) {
				glink_offer(0x1000);
			}
		}
	}
}

static bool
glink_send_pmic(const void *data, uint32_t length)
{
	uint32_t words[4];
	int intent = -1;

	lck_mtx_lock(&glink_lock);
	if (!glink.up || !glink.pmic.open) {
		lck_mtx_unlock(&glink_lock);
		return false;
	}
	for (unsigned n = 0; n < 32; n++) {
		if (glink.pmic.their_intents[n].there && !glink.pmic.their_intents[n].in_use &&
		    glink.pmic.their_intents[n].size >= length) {
			intent = (int)n;
			break;
		}
	}
	if (intent < 0) {
		lck_mtx_unlock(&glink_lock);
		return false;
	}
	glink.pmic.their_intents[intent].in_use = true;
	words[0] = (GLINK_DATA & 0xffff) | ((glink.pmic.ours & 0xffff) << 16);
	words[1] = glink.pmic.their_intents[intent].id;
	words[2] = length;
	words[3] = 0;
	if (!glink_put(words, sizeof(words), data, length)) {
		glink.pmic.their_intents[intent].in_use = false;
		lck_mtx_unlock(&glink_lock);
		return false;
	}
	lck_mtx_unlock(&glink_lock);
	return true;
}

#define MCA_GLINK_READ_PROP             1
#define MCA_GLINK_WRITE_PROP            2
#define MCA_PROP_OVP_VTH                0x00000008u
#define MCA_PROP_WLS_ICL                0x00001003u
#define MCA_PROP_WLS_SUSPEND            0x00001004u
#define MCA_PROP_WLS_CURR               0x00001007u
#define MCA_PROP_CHG_STATUS             0x00002001u
#define MCA_PROP_CHG_TYPE               0x00002002u
#define MCA_PROP_CHG_ENABLE             0x00002003u
#define MCA_PROP_CHG_CURRENT            0x00002005u
#define MCA_PROP_USB_ICL                0x00002008u
#define MCA_PROP_DIAG_2010              0x00002010u
#define MCA_PROP_DIAG_2011              0x00002011u
#define MCA_PROP_QC_VOLT                0x00002013u     /* qcom_subpmic_set_qc_volt: target mV 5000..12000 */
#define MCA_PROP_QC3_VOLT               0x0000201bu
#define MCA_PROP_INPUT_SUSPEND          0x0000201cu
#define MCA_PROP_DIAG_201D              0x0000201du
#define MCA_PROP_QC_VOLT_CMD            0x0000201eu
#define MCA_PROP_PACK_VBAT              0x00002027u
#define MCA_PROP_PACK_IBAT              0x00002028u
#define MCA_PROP_DIAG_2029              0x00002029u
#define MCA_PROP_USB_ONLINE             0x00020001u
#define MCA_PROP_BUS_VOLT               0x00020002u
#define MCA_PROP_USB_SNS_VOLT           0x00020003u
#define MCA_PROP_BUS_CURR               0x00020004u
#define MCA_PROP_PD_VERIFY_PROCESS      0x00021002u
#define MCA_PROP_PD_VERIFIED            0x0002100bu
#define MCA_PROP_PD_TYPE                0x0002000cu
#define MCA_PROP_PD_ADAPTER_ID          0x0002100fu
#define MCA_PROP_PD_USB_VID             0x00021010u
#define MCA_PROP_PD_PRODUCT_VDO         0x00021011u
#define MCA_PROP_PD_ADAPTER_SVID        0x00021012u
#define MCA_PROP_PD_PDOS                0x00021014u
#define MCA_PROP_PD_PPS_MAX_CUR         0x00021016u
#define MCA_PROP_PD_PPS_APDO_MAX        0x00021017u
#define MCA_PROP_PD_SELECT_PPS          0x0002101au
#define MCA_PROP_PD_SET_FIXED_VOLT      0x0002101bu
#define MCA_PROP_PD_PPS_STATUS          0x0002101cu

/* Cross-driver safety & charge-pump hooks implemented in bsd/dev/board/vbat.c */
extern bool hakios_chg_ovpgate_on(void);
extern bool hakios_chg_safe_for_hv(int *vbat_mv_out, int *temp_c_out);
extern void hakios_chg_on_plug(void);
extern void hakios_chg_dump_fault(const char *why);
extern bool hakios_bq_live(int *vbat_mv, int *ibat_ma, int *temp_c);
extern bool hakios_cp_prep_2to1(void);
extern bool hakios_cp_prep_4to1(void);
extern bool hakios_cp_enable(bool on);
extern bool hakios_cp_read_adc(uint16_t raw_out[7], uint8_t *r0b_out, uint8_t *r11_out);
extern bool hakios_wls_probe_log(const char *why);
extern bool hakios_wls_probe_snap(const char *why, char *out, size_t out_cap);
extern bool hakios_wls_clear_int(char *out, size_t out_cap);
extern bool hakios_wls_get_live(int *mode_out, int *vout_mv, int *iout_ma, int *vrect_mv, int *temp_c, int *cep_out);
extern bool hakios_wls_set_vout(uint32_t vout_mv);

/* Compact persistent event ring re-emitted every ~60s so key events survive the 1 MB boot_b tail drop */
#define CHG_HIST_MAX 48
static char chg_hist[CHG_HIST_MAX][112];
static unsigned chg_hist_n;
static unsigned chg_hist_next;

static void __attribute__((format(printf, 1, 2)))
chg_hist_add(const char *fmt, ...)
{
	va_list ap;
	char buf[112];

	va_start(ap, fmt);
	vsnprintf(buf, sizeof(buf), fmt, ap);
	va_end(ap);
	strlcpy(chg_hist[chg_hist_next], buf, sizeof(chg_hist[0]));
	chg_hist_next = (chg_hist_next + 1) % CHG_HIST_MAX;
	if (chg_hist_n < CHG_HIST_MAX) {
		chg_hist_n++;
	}
}

static void
chg_hist_dump(unsigned round)
{
	if (chg_hist_n == 0) {
		return;
	}
	unsigned start = (chg_hist_n < CHG_HIST_MAX) ? 0 : chg_hist_next;
	say("soccp: chg_hist (r=%u n=%u):\n", round, chg_hist_n);
	for (unsigned i = 0; i < chg_hist_n; i++) {
		unsigned idx = (start + i) % CHG_HIST_MAX;
		say("  H%u: %s\n", i, chg_hist[idx]);
	}
}

struct mca_glink_req {
	uint32_t owner;
	uint32_t type;
	uint32_t opcode;
	uint32_t prop_id;
	uint32_t seq_no;
	uint8_t data[256];
} __attribute__((packed));

static uint32_t mca_seq_counter;
static uint32_t fastchg_enabled = 1;
static uint32_t fastchg_9v = 1; /* default 1: test PD 9V/3A (27W) with sc8585 OVPGATE + fast auto-rollback to 5V */
static uint32_t fastchg_qc = 1; /* default 1: test QC/HVDCP 9V (0x2013) for USB-A Xiaomi chargers like MDY-10-EX */
static uint32_t fastchg_qc12 = 1; /* default 1: single gated 12V probe after QC 9V locks (<=14V VUSB_OVP, auto-rollback to 9V) */
static uint32_t fastchg_wls_clr = 1; /* default 1: clear latched nu1671 INT_LO/HI during wireless RX mode 1 */
static uint32_t fastchg_cp = 1; /* default 1: safe 2:1 PPS charge pump (<= 5.0A, sc8585 BUS_OCP=0x16=5.4A) */
static uint32_t fastchg_cp_ma = 5000;
static uint32_t fastchg_cp4 = 0; /* default 0: 4:1 needs ~18.4V PD APDO; disabled so it cannot disturb 2:1 CP */
static uint32_t fastchg_cp4_ma = 3950;
static bool cp_is_4to1;
static bool cp4_blocked;
static unsigned btc_hot_cnt;
static uint32_t fastchg_pps_mv = 10000; /* default 10V PPS APDO for 2:1 CP (2*Vbat+1.2V ~ 9.6-9.7V) */
static uint32_t fastchg_pps_ma = 3000;
static uint32_t fastchg_pd_icl_ma = 2500; /* fixed 9V PD without PPS: soft-step buck ICL 1000->1500->2000->2500 mA */
static uint32_t fastchg_wls = 1; /* default 1: JEITA/VBUS/temp/CEP-guarded soft-stepped wireless ICL */
static uint32_t fastchg_wls_ma = 1300;
static uint32_t fastchg_wls_vout = 12000; /* default 12V public Qi EPP target (0=leave TX default, 9000..15000mV) */
static bool fastchg_args_parsed;

/* Read-only live charging telemetry for rear-screen power gauge (reard) */
SYSCTL_DECL(_kern_hakios);
static int chg_live_vbus_mv;
static int chg_live_ibus_ma;
static int chg_live_power_mw;
static int chg_live_cp_mode;   /* 0=USB/PD Buck, 2=2:1 PPS, 4=4:1 PPS, 9=QC, 10=Wireless */
static int chg_live_peak_mw;
static int chg_live_vbat_mv;
SYSCTL_INT(_kern_hakios, OID_AUTO, chg_vbus_mv, CTLFLAG_RD | CTLFLAG_LOCKED,
    &chg_live_vbus_mv, 0, "live charger VBUS in mV");
SYSCTL_INT(_kern_hakios, OID_AUTO, chg_ibus_ma, CTLFLAG_RD | CTLFLAG_LOCKED,
    &chg_live_ibus_ma, 0, "live charger total IBUS in mA");
SYSCTL_INT(_kern_hakios, OID_AUTO, chg_power_mw, CTLFLAG_RD | CTLFLAG_LOCKED,
    &chg_live_power_mw, 0, "live charging power in mW");
SYSCTL_INT(_kern_hakios, OID_AUTO, chg_cp_mode, CTLFLAG_RD | CTLFLAG_LOCKED,
    &chg_live_cp_mode, 0, "live charge mode: 0=Buck/PD, 2=2:1, 4=4:1, 9=QC, 10=WLS");
SYSCTL_INT(_kern_hakios, OID_AUTO, chg_peak_mw, CTLFLAG_RD | CTLFLAG_LOCKED,
    &chg_live_peak_mw, 0, "peak charging power this session in mW");
SYSCTL_INT(_kern_hakios, OID_AUTO, chg_vbat_mv, CTLFLAG_RD | CTLFLAG_LOCKED,
    &chg_live_vbat_mv, 0, "live battery pack voltage in mV");
static uint32_t pps5_min_mv, pps5_max_mv, pps5_max_ma;
static uint32_t pps20_min_mv, pps20_max_mv, pps20_max_ma;
static unsigned fastchg_next_poll_ms = 1000;

static bool soccp_glink_rpc_seq(uint32_t owner, uint32_t opcode, bool check_mca_seq, uint32_t prop_id, uint32_t seq,
    const void *tx, uint32_t tx_len, void *rx, uint32_t rx_cap, uint32_t *rx_len_out);

static bool
soccp_glink_rpc(uint32_t owner, uint32_t opcode, const void *tx, uint32_t tx_len,
    void *rx, uint32_t rx_cap, uint32_t *rx_len_out)
{
	return soccp_glink_rpc_seq(owner, opcode, false, 0, 0, tx, tx_len, rx, rx_cap, rx_len_out);
}

static bool
mca_glink_rpc(uint32_t opcode, uint32_t prop_id, const void *tx, uint32_t tx_len, void *rx, uint32_t rx_len)
{
	struct mca_glink_req req;
	uint32_t resp[70];
	uint32_t rlen = 0;
	uint32_t seq = ++mca_seq_counter;

	bzero(&req, sizeof(req));
	bzero(resp, sizeof(resp));
	req.owner = BATTMGR_OWNER;
	req.type = BATTMGR_REQUEST;
	req.opcode = opcode;
	req.prop_id = prop_id;
	req.seq_no = seq;
	if (tx != NULL && tx_len > 0) {
		memcpy(req.data, tx, tx_len > sizeof(req.data) ? sizeof(req.data) : tx_len);
	}
	/* Match mca_adsp_glink_callback(): owner, type=1, opcode, prop_id, result=0, seq_no */
	if (!soccp_glink_rpc_seq(BATTMGR_OWNER, opcode, true, prop_id, seq,
	    &req, sizeof(req), resp, sizeof(resp), &rlen)) {
		return false;
	}
	if (rlen < 24 || resp[0] != BATTMGR_OWNER || resp[1] != BATTMGR_REQUEST ||
	    resp[2] != opcode || resp[3] != prop_id || resp[4] != 0 || resp[5] != seq) {
		return false;
	}
	if (rx != NULL && rx_len > 0) {
		uint32_t avail = rlen > 24 ? rlen - 24 : 0;
		uint32_t copy = rx_len < avail ? rx_len : avail;
		if (copy > 0) {
			memcpy(rx, &resp[6], copy);
		}
	}
	return true;
}

static bool
mca_read_u32(uint32_t prop_id, uint32_t *val)
{
	*val = 0;
	return mca_glink_rpc(MCA_GLINK_READ_PROP, prop_id, NULL, 0, val, sizeof(*val));
}

static bool
mca_read_buf(uint32_t prop_id, void *buf, uint32_t len)
{
	bzero(buf, len);
	return mca_glink_rpc(MCA_GLINK_READ_PROP, prop_id, NULL, 0, buf, len);
}

static bool
mca_write_u32(uint32_t prop_id, uint32_t val)
{
	return mca_glink_rpc(MCA_GLINK_WRITE_PROP, prop_id, &val, sizeof(val), NULL, 0);
}

static bool
mca_write_u8(uint32_t prop_id, uint8_t val)
{
	return mca_glink_rpc(MCA_GLINK_WRITE_PROP, prop_id, &val, sizeof(val), NULL, 0);
}

static void
soccp_fastchg_parse_args(void)
{
	if (fastchg_args_parsed) {
		return;
	}
	fastchg_args_parsed = true;
	PE_parse_boot_argn("fastchg", &fastchg_enabled, sizeof(fastchg_enabled));
	PE_parse_boot_argn("fastchg_9v", &fastchg_9v, sizeof(fastchg_9v));
	PE_parse_boot_argn("fastchg_qc", &fastchg_qc, sizeof(fastchg_qc));
	PE_parse_boot_argn("fastchg_qc12", &fastchg_qc12, sizeof(fastchg_qc12));
	PE_parse_boot_argn("wls_clr", &fastchg_wls_clr, sizeof(fastchg_wls_clr));
	PE_parse_boot_argn("fastchg_cp", &fastchg_cp, sizeof(fastchg_cp));
	PE_parse_boot_argn("fastchg_cp_ma", &fastchg_cp_ma, sizeof(fastchg_cp_ma));
	PE_parse_boot_argn("fastchg_cp4", &fastchg_cp4, sizeof(fastchg_cp4));
	PE_parse_boot_argn("fastchg_cp4_ma", &fastchg_cp4_ma, sizeof(fastchg_cp4_ma));
	PE_parse_boot_argn("fastchg_pps_mv", &fastchg_pps_mv, sizeof(fastchg_pps_mv));
	PE_parse_boot_argn("fastchg_pps_ma", &fastchg_pps_ma, sizeof(fastchg_pps_ma));
	PE_parse_boot_argn("fastchg_pd_icl_ma", &fastchg_pd_icl_ma, sizeof(fastchg_pd_icl_ma));
	PE_parse_boot_argn("fastchg_wls", &fastchg_wls, sizeof(fastchg_wls));
	PE_parse_boot_argn("fastchg_wls_ma", &fastchg_wls_ma, sizeof(fastchg_wls_ma));
	PE_parse_boot_argn("wls_vout", &fastchg_wls_vout, sizeof(fastchg_wls_vout));
	if (fastchg_pd_icl_ma < 500) {
		fastchg_pd_icl_ma = 500;
	} else if (fastchg_pd_icl_ma > 2500) {
		fastchg_pd_icl_ma = 2500;
	}
	if (fastchg_wls_ma < 500) {
		fastchg_wls_ma = 500;
	} else if (fastchg_wls_ma > 1800) {
		fastchg_wls_ma = 1800;
	}
	if (fastchg_wls_vout != 0) {
		if (fastchg_wls_vout < 9000) {
			fastchg_wls_vout = 9000;
		} else if (fastchg_wls_vout > 15000) {
			fastchg_wls_vout = 15000;
		}
	}
	if (fastchg_cp_ma > 5000) {
		fastchg_cp_ma = 5000;
	}
	if (fastchg_cp4_ma > 4000) {
		fastchg_cp4_ma = 4000;
	}
	if (fastchg_pps_ma > 3500) {
		fastchg_pps_ma = 3500;
	}
	if (fastchg_pps_mv > 10500) {
		fastchg_pps_mv = 10500;
	}
}

static void
soccp_log_pd_caps(void)
{
	uint32_t svid = 0, aid = 0, vid = 0, vdo = 0, vproc = 0, verified = 0, pps_sts = 0;
	uint32_t pdos[28] = { 0 }; /* up to 7 PDOs * 16 B (USB PD 3.x max) */
	unsigned n_pdos = 7;
	bool ok_svid = mca_read_u32(MCA_PROP_PD_ADAPTER_SVID, &svid);
	bool ok_aid = mca_read_u32(MCA_PROP_PD_ADAPTER_ID, &aid);
	bool ok_vid = mca_read_u32(MCA_PROP_PD_USB_VID, &vid);
	bool ok_vdo = mca_read_u32(MCA_PROP_PD_PRODUCT_VDO, &vdo);
	bool ok_vp = mca_read_u32(MCA_PROP_PD_VERIFY_PROCESS, &vproc);
	bool ok_ver = mca_read_u32(MCA_PROP_PD_VERIFIED, &verified);
	bool ok_psts = mca_read_u32(MCA_PROP_PD_PPS_STATUS, &pps_sts);
	bool ok_pdos = mca_read_buf(MCA_PROP_PD_PDOS, pdos, sizeof(pdos));

	pps5_min_mv = pps5_max_mv = pps5_max_ma = 0;
	pps20_min_mv = pps20_max_mv = pps20_max_ma = 0;
	if (!ok_pdos) {
		n_pdos = 4;
		ok_pdos = mca_read_buf(MCA_PROP_PD_PDOS, pdos, 4 * 16);
	}
	say("soccp: fastchg: pd_caps svid=%#x(%d) aid=%#x(%d) vid=%#x(%d) vdo=%#x(%d) vproc=%u(%d) verified=%u(%d) pps_sts=%#x(%d) pdos_ok=%d(n=%u)\n",
	    svid, ok_svid, aid, ok_aid, vid, ok_vid, vdo, ok_vdo, vproc, ok_vp, verified, ok_ver, pps_sts, ok_psts, ok_pdos, n_pdos);
	if (svid != 0 || aid != 0 || vid != 0 || vdo != 0 || verified != 0) {
		chg_hist_add("id svid=%#x aid=%#x vid=%#x vdo=%#x ver=%u", svid, aid, vid, vdo, verified);
	}
	if (ok_pdos) {
		for (unsigned i = 0; i < n_pdos; i++) {
			uint32_t *e = &pdos[i * 4];
			if (e[0] == 0 && e[1] == 0 && e[2] == 0 && e[3] == 0) {
				continue;
			}
			say("soccp: fastchg: pdo%u min=%u mV max=%u mV ma=%u mA flags=%#x\n",
			    i, e[0], e[1], e[2], e[3]);
			chg_hist_add("pdo%u %u-%u/%u f%x", i, e[0], e[1], e[2], e[3]);
			if ((e[3] & 0x3) == 0x3 && e[1] >= 10000 && e[1] <= 12000 && e[2] >= 3000) {
				pps5_min_mv = e[0];
				pps5_max_mv = e[1];
				pps5_max_ma = e[2];
			} else if ((e[3] & 0x3) == 0x3 && e[1] >= 19000 && e[2] >= 3000) {
				pps20_min_mv = e[0];
				pps20_max_mv = e[1];
				pps20_max_ma = e[2];
			}
		}
	}
}

static bool
soccp_select_pps(uint32_t mv, uint32_t ma)
{
	uint32_t req = ((mv / 20u) << 16) | (ma / 50u);
	return mca_write_u32(MCA_PROP_PD_SELECT_PPS, req);
}

static void
soccp_mca_fastchg_step(unsigned round, uint32_t *last_vbus)
{
	static bool was_plugged;
	static bool hv_requested;
	static bool hv_blocked;
	static bool qc_requested;
	static bool qc_blocked;
	static bool qc12_tried;
	static bool qc12_active;
	static bool qc12_defer_logged;
	static bool wls_seen;
	static unsigned wls_poll_cnt;
	static unsigned wls_clr_cnt;
	static unsigned wls_last_log_cnt;
	static unsigned wls_miss_cnt;
	static uint32_t wls_icl_cur;
	static uint32_t wls_session_cap_ma;
	static unsigned last_wls_drop_sec;
	static unsigned wls_vout_tries;
	static unsigned wls_vout_wait;
	static bool wls_vout_done;
	static bool last_wls_attached;
	static unsigned wls_hold_rounds, wls_step_rounds, wls_soft_bad_rounds, wls_recover_rounds;
	static uint32_t peak_mw;
	static unsigned last_hist_dump_sec;
	static bool cp_active;
	static bool cp_blocked;
	static unsigned cp_stalls;
	static uint32_t cp_vreq_mv;
	static uint32_t cp_ireq_ma;
	static bool pd_caps_logged;
	static uint32_t last_caps_pd_type;
	static unsigned icl_writes;
	static uint32_t last_fcc_ma;
	static unsigned fcc_fails;
	static bool last_pc_usb;
	static uint32_t pd_icl_cur;
	static unsigned pd_icl_hold_rounds, pd_icl_step_rounds;
	uint32_t online = 0, vbus = 0, ibus = 0, icl = 0, chg_type = 0, chg_sts = 0;
	uint32_t pd_type = 0, pps_max = 0, pps_cur = 0, wls_icl = 0, wls_curr = 0;
	uint32_t ovp_vth = 0, pack_vbat = 0, pack_ibat = 0;

	fastchg_next_poll_ms = 500; /* fast plug & wireless attach detection */

	bool ok_vbus = mca_read_u32(MCA_PROP_BUS_VOLT, &vbus);
	bool ok_ibus = mca_read_u32(MCA_PROP_BUS_CURR, &ibus);
	bool ok_icl = mca_read_u32(MCA_PROP_USB_ICL, &icl);
	(void)mca_read_u32(MCA_PROP_USB_ONLINE, &online);
	bool ok_chg_type = mca_read_u32(MCA_PROP_CHG_TYPE, &chg_type);
	(void)mca_read_u32(MCA_PROP_CHG_STATUS, &chg_sts);
	bool ok_pd_type = mca_read_u32(MCA_PROP_PD_TYPE, &pd_type);
	(void)mca_read_u32(MCA_PROP_PACK_VBAT, &pack_vbat);
	(void)mca_read_u32(MCA_PROP_PACK_IBAT, &pack_ibat); /* qcom_subpmic sign: negative=charging, positive=discharging */

	/* MCA_PROP_BUS_VOLT is in uV; MCA_PROP_BUS_CURR is in uA */
	uint32_t vbus_mv = vbus / 1000u;
	uint32_t ibus_ma = ibus / 1000u;
	uint32_t icl_ma = (icl > 50000u) ? (icl / 1000u) : icl;
	bool plugged = ((ok_vbus && vbus_mv >= 4000) || online != 0);
	bool edge = (plugged != was_plugged);
	/* Wireless RX presents online=0, pd=0, vbus>=3500 mV (often type=1/3, sts=3/7)
	 * before nu1671 probe sets wls_seen; detect it independently of stale DWC3 mux
	 * flags so the PC-USB 500 mA clamp or wired 3000 mA unlock never fires on wireless. */
	uint64_t now_ns = 0;
	absolutetime_to_nanoseconds(mach_absolute_time(), &now_ns);
	unsigned now_sec = (unsigned)(now_ns / NSEC_PER_SEC);
	bool wls_attached = (wls_seen && online == 0) ||
	    (online == 0 && pd_type == 0 && vbus_mv >= 3500);
	/* Publish wireless state immediately so vbat_look() wakes up without waiting for 12V/current ramp. */
	__atomic_store_n(&soccp_wls_active, wls_attached ? 1u : 0u, __ATOMIC_RELEASE);
	if (wls_attached && !last_wls_attached) {
		say("soccp: wls_attach: r=%u vbus=%u ibus=%u online=%u pd=%u t=%u ms\n",
		    round, vbus_mv, ibus_ma, online, pd_type, (unsigned)(now_ns / 1000000ULL));
		/* Restart soft-stepping from 500 mA on every attach; keep session cap across fast TX brownout reconnects (<=15s). */
		wls_icl_cur = 0;
		wls_hold_rounds = 0;
		wls_step_rounds = 0;
		wls_soft_bad_rounds = 0;
		wls_recover_rounds = 0;
		wls_vout_tries = 0;
		wls_vout_wait = 0;
		wls_vout_done = false;
		if (last_wls_drop_sec == 0 || now_sec > last_wls_drop_sec + 15) {
			wls_session_cap_ma = 0;
		} else if (wls_session_cap_ma > 0) {
			say("soccp: wls fast reconnect, keeping cap=%umA\n", wls_session_cap_ma);
		}
	}
	last_wls_attached = wls_attached;

	if (round <= 3 || round % 12 == 0 || edge ||
	    (vbus_mv > *last_vbus ? vbus_mv - *last_vbus : *last_vbus - vbus_mv) >= 500) {
		bool ok_ovp = mca_read_u32(MCA_PROP_OVP_VTH, &ovp_vth);
		(void)mca_read_u32(MCA_PROP_PD_PPS_APDO_MAX, &pps_max);
		(void)mca_read_u32(MCA_PROP_PD_PPS_MAX_CUR, &pps_cur);
		(void)mca_read_u32(MCA_PROP_WLS_ICL, &wls_icl);
		(void)mca_read_u32(MCA_PROP_WLS_CURR, &wls_curr);
		say("soccp: fastchg: r=%u ok=%d/%d/%d/%d online=%u vbus=%u mV ibus=%u mA icl=%u ovp=%u type=%u sts=%u pd=%u pps=%u/%u vbat=%u ibat=%d wls=%u/%u\n",
		    round, ok_vbus, ok_ibus, ok_icl, ok_ovp, online, vbus_mv, ibus_ma, icl_ma, ovp_vth,
		    chg_type, chg_sts, pd_type, pps_max, pps_cur, pack_vbat, (int32_t)pack_ibat, wls_icl, wls_curr);
	}
	*last_vbus = vbus_mv;
	if (plugged) {
		int bmv = 0, bma = 0, btc = 0;
		bool bq_ok = hakios_bq_live(&bmv, &bma, &btc);
		int mode = (wls_seen && online == 0) ? 10 : (cp_active ? (cp_is_4to1 ? 4 : 2) : (qc12_active || qc_requested ? 9 : 0));
		int pw_mw = (bq_ok && bmv > 0 && bma > 0)
		    ? (int)(((int64_t)bmv * (int64_t)bma) / 1000)
		    : (int)(((int64_t)vbus_mv * (int64_t)ibus_ma) / 1000);
		chg_live_vbus_mv = (int)vbus_mv;
		chg_live_ibus_ma = (int)ibus_ma;
		chg_live_vbat_mv = bq_ok ? bmv : (int)pack_vbat;
		chg_live_power_mw = pw_mw;
		chg_live_cp_mode = mode;
		if ((uint32_t)pw_mw > peak_mw && bq_ok && bma > 0) {
			chg_live_peak_mw = pw_mw;
		} else if ((int)peak_mw > chg_live_peak_mw) {
			chg_live_peak_mw = (int)peak_mw;
		} else if (pw_mw > chg_live_peak_mw) {
			chg_live_peak_mw = pw_mw;
		}
		/* Wireless charging soft-stepped ICL: JEITA + VBUS guard (pure wireless only) */
		if (online != 0) {
			wls_icl_cur = 0; /* wired path took over (USB plugged on wireless, or wireless removed) */
			wls_session_cap_ma = 0;
			last_wls_drop_sec = 0;
			wls_vout_tries = 0;
			wls_vout_wait = 0;
			wls_vout_done = false;
			wls_hold_rounds = 0;
			wls_step_rounds = 0;
			wls_soft_bad_rounds = 0;
			wls_recover_rounds = 0;
		}
		if (fastchg_wls && wls_attached) {
			int w_mode = 0, w_vo = 0, w_io = 0, w_vr = 0, w_tc = 0, w_cep = 0;
			bool w_live = hakios_wls_get_live(&w_mode, &w_vo, &w_io, &w_vr, &w_tc, &w_cep);
			uint32_t wls_eff_cap = fastchg_wls_ma;
			if (wls_session_cap_ma > 0 && wls_session_cap_ma < wls_eff_cap) {
				wls_eff_cap = wls_session_cap_ma;
			}
			if (wls_icl_cur == 0) {
				/* On steady wireless (>=9V), start at 900 mA so bq27z561 turns positive immediately
				 * instead of taking 5-6 s to climb 500->700->900 mA before iOS shows charging UI. */
				uint32_t start_ma = (vbus_mv >= 9000) ? 900u : 500u;
				if (start_ma > wls_eff_cap) {
					start_ma = wls_eff_cap;
				}
				wls_icl_cur = start_ma;
				(void)mca_write_u8(MCA_PROP_WLS_SUSPEND, 0);
				(void)mca_write_u32(MCA_PROP_WLS_ICL, wls_icl_cur);
			}
			/* Request public Qi EPP higher VOUT (default 12V) once RX settles so 13-15W draws lower current and heat. */
			if (fastchg_wls_vout > 0 && !wls_vout_done && w_live && w_mode == 1 &&
			    wls_icl_cur >= 500 && vbus_mv >= 9500) {
				if (w_vo >= (int)fastchg_wls_vout - 400) {
					wls_vout_done = true;
					say("soccp: wls vout locked at %dmV (target=%umV)\n", w_vo, fastchg_wls_vout);
					chg_hist_add("r=%u wvout=%d ok", round, w_vo);
				} else if (wls_vout_wait > 0) {
					wls_vout_wait--;
				} else if (wls_vout_tries < 2 && w_tc < 55 && w_cep >= -2 && w_cep <= 2) {
					wls_vout_tries++;
					wls_vout_wait = 3;
					if (hakios_wls_set_vout(fastchg_wls_vout)) {
						chg_hist_add("r=%u wvout_req=%u t=%u", round, fastchg_wls_vout, wls_vout_tries);
					}
				} else if (wls_vout_tries >= 2) {
					wls_vout_done = true;
					say("soccp: wls vout target %umV not adopted (actual=%dmV), keeping TX default\n",
					    fastchg_wls_vout, w_vo);
				}
			}
			/* Guardrails:
			 * - hard_rollback: severe voltage droop (<8500 mV) or pack JEITA limit (btc >= 42 C) -> 500 mA, cap down 200 mA
			 * - soft_rollback: high-power droop (<9500 mV), CEP spike (>=10), or nu1671 die temp (>=72 C) -> step down 100 mA & cap
			 * - cap recovery: if cooled (<=58 C die, <=39 C pack, >=10V) for 15 rounds, lift cap by +100 mA back toward fastchg_wls_ma
			 * - Step up: 500->700->900->1000 (200 mA / 2 rounds), then 1000->1100->1200->1300 (100 mA / 3 rounds) */
			bool hard_rollback = (vbus_mv < 8500) || (bq_ok && (bmv >= 4380 || btc >= 42));
			/* nu1671 temp is internal die temperature (reads ~15-22 C above bq pack temp under load).
			 * Keep pack temp (btc < 42 C) strictly enforced while allowing die temp up to 72 C before soft rollback. */
			bool soft_bad = (wls_icl_cur > 900) &&
			    ((vbus_mv < 9500) || (w_live && (w_tc >= 72 || w_cep >= 10)));
			if (soft_bad) {
				wls_soft_bad_rounds++;
			} else {
				wls_soft_bad_rounds = 0;
			}
			/* Gradually lift a previous thermal soft-cap once die and pack have cooled cleanly. */
			if (!hard_rollback && !soft_bad && wls_session_cap_ma > 0 && wls_session_cap_ma < fastchg_wls_ma &&
			    vbus_mv >= 10000 && (!bq_ok || (bmv <= 4320 && btc <= 39)) &&
			    (!w_live || (w_tc <= 58 && w_cep >= -3 && w_cep <= 3))) {
				if (++wls_recover_rounds >= 15) {
					wls_recover_rounds = 0;
					wls_session_cap_ma += 100;
					if (wls_session_cap_ma >= fastchg_wls_ma) {
						wls_session_cap_ma = 0;
					}
					wls_eff_cap = (wls_session_cap_ma > 0 && wls_session_cap_ma < fastchg_wls_ma)
					    ? wls_session_cap_ma : fastchg_wls_ma;
					say("soccp: wls cooled (nt=%d btc=%d), cap lifted to %umA\n", w_tc, btc, wls_eff_cap);
					chg_hist_add("r=%u wcap_up=%u nt=%d", round, wls_eff_cap, w_tc);
				}
			} else {
				wls_recover_rounds = 0;
			}
			/* Debounce single-round ta=0->6 negotiation transients (1 frame CEP spike / int=0x0400). */
			bool soft_rollback = (wls_soft_bad_rounds >= 2);
			if (hard_rollback) {
				if (wls_icl_cur > 500) {
					uint32_t cap = wls_icl_cur > 700 ? wls_icl_cur - 200 : 500;
					if (wls_session_cap_ma == 0 || cap < wls_session_cap_ma) {
						wls_session_cap_ma = cap;
					}
					last_wls_drop_sec = now_sec;
					wls_icl_cur = 500;
					wls_hold_rounds = 20;
					wls_step_rounds = 0;
					wls_soft_bad_rounds = 0;
					(void)mca_write_u8(MCA_PROP_WLS_SUSPEND, 0);
					(void)mca_write_u32(MCA_PROP_WLS_ICL, 500);
					say("soccp: wls hard rollback to 500mA (cap=%u vbus=%u nt=%d cep=%d bmv=%d btc=%d)\n",
					    wls_session_cap_ma, vbus_mv, w_tc, w_cep, bmv, btc);
					chg_hist_add("r=%u wrb500 cap=%u v=%u nt=%d c=%d", round, wls_session_cap_ma, vbus_mv, w_tc, w_cep);
				}
			} else if (soft_rollback) {
				uint32_t next_icl = (wls_icl_cur > 1000) ? (wls_icl_cur - 100) : 900;
				if (next_icl < 900) next_icl = 900;
				if (wls_session_cap_ma == 0 || next_icl < wls_session_cap_ma) {
					wls_session_cap_ma = next_icl;
				}
				wls_hold_rounds = 20;
				wls_step_rounds = 0;
				wls_soft_bad_rounds = 0;
				(void)mca_write_u8(MCA_PROP_WLS_SUSPEND, 0);
				(void)mca_write_u32(MCA_PROP_WLS_ICL, next_icl);
				say("soccp: wls soft rollback to %umA (cap=%u vbus=%u nt=%d cep=%d bmv=%d btc=%d)\n",
				    next_icl, wls_session_cap_ma, vbus_mv, w_tc, w_cep, bmv, btc);
				chg_hist_add("r=%u wrb=%u cap=%u v=%u nt=%d c=%d", round, next_icl, wls_session_cap_ma, vbus_mv, w_tc, w_cep);
				wls_icl_cur = next_icl;
			} else if (wls_hold_rounds > 0) {
				wls_hold_rounds--;
			} else if (wls_icl_cur < wls_eff_cap) {
				bool high = (wls_icl_cur >= 1000);
				bool can_step = high
				    ? ((vbus_mv >= 9800) && (!bq_ok || (bmv <= 4320 && btc <= 39)) &&
				       (!w_live || (w_tc <= 62 && w_cep >= -3 && w_cep <= 3)))
				    : ((vbus_mv >= 8800) && (!bq_ok || (bmv <= 4350 && btc <= 40)) &&
				       (!w_live || w_tc <= 60));
				unsigned need_rounds = high ? 3u : 2u;
				if (!can_step) {
					wls_step_rounds = 0;
				} else if (++wls_step_rounds >= need_rounds) {
					wls_step_rounds = 0;
					uint32_t next_step = high ? (wls_icl_cur + 100) : (wls_icl_cur + 200);
					if (!high && next_step > 1000) next_step = 1000;
					if (next_step > wls_eff_cap) next_step = wls_eff_cap;
					if (next_step > wls_icl_cur) {
						wls_icl_cur = next_step;
						(void)mca_write_u8(MCA_PROP_WLS_SUSPEND, 0);
						(void)mca_write_u32(MCA_PROP_WLS_ICL, wls_icl_cur);
						say("soccp: wls step up to %umA (target=%u cap=%u vo=%d nt=%d cep=%d)\n",
						    wls_icl_cur, fastchg_wls_ma, wls_eff_cap, w_vo, w_tc, w_cep);
					}
				}
			}
		}
	} else {
		/* Clear live charging telemetry on unplug; wireless probe below restores cp_mode=10 if still charging */
		chg_live_vbus_mv = 0;
		chg_live_ibus_ma = 0;
		chg_live_power_mw = 0;
		chg_live_cp_mode = 0;
	}

	/* Periodic chg_hist replay so key events survive the 1 MB boot_b tail drop */
	{
		uint64_t up_ns = 0;
		absolutetime_to_nanoseconds(mach_absolute_time(), &up_ns);
		unsigned up_sec = (unsigned)(up_ns / NSEC_PER_SEC);
		if (up_sec >= last_hist_dump_sec + 60) {
			last_hist_dump_sec = up_sec;
			chg_hist_dump(round);
		}
	}

	if (!plugged) {
		__atomic_store_n(&soccp_pc_usb_active, 0u, __ATOMIC_RELEASE);
		__atomic_store_n(&soccp_wls_active, 0u, __ATOMIC_RELEASE);
		__atomic_store_n(&soccp_pd_dcp_active, 0u, __ATOMIC_RELEASE);
		last_pc_usb = false;
		last_wls_attached = false;
		if (was_plugged && wls_seen) {
			last_wls_drop_sec = now_sec;
		} else if (last_wls_drop_sec > 0 && now_sec > last_wls_drop_sec + 15) {
			wls_session_cap_ma = 0;
			last_wls_drop_sec = 0;
		}
		wls_icl_cur = 0;
		wls_vout_tries = 0;
		wls_vout_wait = 0;
		wls_vout_done = false;
		wls_hold_rounds = 0;
		wls_step_rounds = 0;
		wls_soft_bad_rounds = 0;
		wls_recover_rounds = 0;
		pd_icl_cur = 0;
		pd_icl_hold_rounds = 0;
		pd_icl_step_rounds = 0;
		if (cp_active) {
			(void)hakios_cp_enable(false);
			chg_hist_add("r=%u unplug cp_off", round);
		}
		if (was_plugged) {
			if (wls_seen) {
				char wsnap[96] = { 0 };
				bool w_ok = hakios_wls_probe_snap("wls_unplug", wsnap, sizeof(wsnap));
				chg_hist_add("r=%u wdrop=%d %s", round, w_ok, w_ok ? wsnap : "noack");
				wls_seen = false;
			}
			chg_hist_add("r=%u unplug v=%u pd=%u qc=%d pk=%umW", round, vbus_mv, pd_type, qc_requested, peak_mw);
			hv_requested = false;
			hv_blocked = false;
			qc_requested = false;
			qc_blocked = false;
			qc12_tried = false;
			qc12_active = false;
			qc12_defer_logged = false;
			wls_icl_cur = 0; /* reset on unplug; re-initialized from live WLS_ICL on next plug */
			wls_hold_rounds = 0;
			wls_step_rounds = 0;
			wls_clr_cnt = 0;
			wls_last_log_cnt = 0;
			wls_miss_cnt = 0;
			cp_active = false;
			cp_blocked = false;
			cp_stalls = 0;
			cp_vreq_mv = 0;
			cp_ireq_ma = 0;
			cp_is_4to1 = false;
			cp4_blocked = false;
			btc_hot_cnt = 0;
			pd_caps_logged = false;
			last_caps_pd_type = 0;
			icl_writes = 0;
			last_fcc_ma = 0;
			fcc_fails = 0;
			peak_mw = 0;
			chg_live_vbus_mv = 0;
			chg_live_ibus_ma = 0;
			chg_live_power_mw = 0;
			chg_live_cp_mode = 0;
			chg_live_peak_mw = 0;
			pps5_min_mv = pps5_max_mv = pps5_max_ma = 0;
			pps20_min_mv = pps20_max_mv = pps20_max_ma = 0;
		}
		was_plugged = false;
		/* Runtime read-only wireless RX (nu1671@34) telemetry to capture wireless drop root cause */
		if (++wls_poll_cnt >= 15) {
			int bmv = 0, bma = 0, btc = 0;
			bool bq_ok = hakios_bq_live(&bmv, &bma, &btc);
			wls_poll_cnt = 0;
			if (bq_ok && bma > 50) {
				char wsnap[96] = { 0 };
				chg_live_vbus_mv = 0;
				chg_live_ibus_ma = bma;
				chg_live_vbat_mv = bmv;
				chg_live_power_mw = (bmv > 0) ? (int)(((int64_t)bmv * (int64_t)bma) / 1000) : 0;
				chg_live_cp_mode = 10;
				if (chg_live_power_mw > chg_live_peak_mw) {
					chg_live_peak_mw = chg_live_power_mw;
				}
				bool w_ok = hakios_wls_probe_snap("wls_chg", wsnap, sizeof(wsnap));
				if (w_ok != wls_seen) {
					wls_seen = w_ok;
					chg_hist_add("r=%u wls=%d %s", round, w_ok, w_ok ? wsnap : "noack");
				}
			} else if (wls_seen) {
				char wsnap[96] = { 0 };
				bool w_ok = hakios_wls_probe_snap("wls_drop", wsnap, sizeof(wsnap));
				wls_seen = w_ok;
				chg_hist_add("r=%u wdrop=%d %s", round, w_ok, w_ok ? wsnap : "noack");
			}
		}
		return;
	}

	/* Safety rollback: if an HV request caused VBUS to collapse (external OVP cutoff), drop back to 5V */
	if ((hv_requested || qc_requested) && ok_vbus && vbus_mv < 3500) {
		if (cp_active) {
			(void)hakios_cp_enable(false);
			cp_active = false;
		}
		cp_blocked = true;
		bool rb = qc_requested ? mca_write_u32(MCA_PROP_QC_VOLT, 5000)
		    : mca_write_u32(MCA_PROP_PD_SET_FIXED_VOLT, 5000);
		chg_hist_add("r=%u COLLAPSE v=%u qc=%d rb=%d", round, vbus_mv, qc_requested, rb);
		hv_requested = false;
		hv_blocked = true;
		qc_requested = false;
		qc_blocked = true;
		say("soccp: fastchg: VBUS collapsed to %u mV after HV request; rolled back to 5V (%d) [blocked until unplug]\n",
		    vbus_mv, rb);
		hakios_chg_dump_fault("vbus collapsed after HV request");
	}

	if (edge || round == 0) {
		if (cp_active) {
			(void)hakios_cp_enable(false);
			cp_active = false;
		}
		cp_blocked = false;
		cp_stalls = 0;
		hv_requested = false;
		hv_blocked = false;
		qc_requested = false;
		qc_blocked = false;
		qc12_tried = false;
		qc12_active = false;
		qc12_defer_logged = false;
		wls_clr_cnt = 0;
		wls_last_log_cnt = 0;
		wls_miss_cnt = 0;
		wls_icl_cur = 0;
		wls_hold_rounds = 0;
		wls_step_rounds = 0;
		wls_soft_bad_rounds = 0;
		wls_recover_rounds = 0;
		pd_icl_cur = 0;
		pd_icl_hold_rounds = 0;
		pd_icl_step_rounds = 0;
		/* Wireless plug-in must NOT trigger the sc8585 hard reset (REG_RST -> NOT CONFIRMED) */
		if (online != 0 || pd_type != 0) {
			hakios_chg_on_plug();
		}
		(void)mca_write_u8(MCA_PROP_INPUT_SUSPEND, 0);
		(void)mca_write_u8(MCA_PROP_CHG_ENABLE, 1);
		icl_writes = 0;
		pd_caps_logged = false;
		last_caps_pd_type = 0;
		last_fcc_ma = 0;
		fcc_fails = 0;
		peak_mw = 0;
		chg_hist_add("r=%u plug v=%u i=%u type=%u pd=%u", round, vbus_mv, ibus_ma, chg_type, pd_type);
	}
	was_plugged = true;

	/*
	 * In ios-log-new7..new9, Xiaomi 30W wireless pad appeared as online=1, vbus~10980 mV, pd=0,
	 * bypassing the !plugged telemetry branch. Poll nu1671@34 every 1 s during pd=0 sessions
	 * so INT_LO clears promptly instead of waiting 15 s (5 * 3 s).
	 */
	if (pd_type == 0 && (wls_seen || edge || round == 0 || ++wls_miss_cnt >= 5)) {
		char wsnap[128] = { 0 };
		wls_miss_cnt = 0;
		if (hakios_wls_probe_snap("wls_vbus", wsnap, sizeof(wsnap))) {
			if (!wls_seen || edge || round == 0) {
				chg_hist_add("r=%u wv %s", round, wsnap);
				wls_last_log_cnt = 0;
			} else if (++wls_last_log_cnt >= 10) {
				wls_last_log_cnt = 0;
				say("soccp: wls telemetry r=%u %s\n", round, wsnap);
				chg_hist_add("r=%u wt %s", round, wsnap);
			}
			if (fastchg_wls_clr && strnstr(wsnap, "m=1 ", sizeof(wsnap)) != NULL &&
			    strnstr(wsnap, "i=0000 ", sizeof(wsnap)) == NULL) {
				char csnap[96] = { 0 };
				bool cok = hakios_wls_clear_int(csnap, sizeof(csnap));
				if (wls_clr_cnt < 6 || (wls_clr_cnt % 10 == 0)) {
					chg_hist_add("r=%u wc=%d n=%u %s", round, cok, wls_clr_cnt, csnap);
				}
				wls_clr_cnt++;
			}
			wls_seen = true;
		}
	}

	/* Track peak charging wattage in chg_hist so it survives ring buffer wrap */
	if (ok_vbus && ok_ibus) {
		uint32_t cur_mw = (vbus_mv * ibus_ma) / 1000u;
		if (cur_mw >= peak_mw + 1000u) {
			int bmv = 0, bma = 0, btc = 0;
			(void)hakios_bq_live(&bmv, &bma, &btc);
			peak_mw = cur_mw;
			chg_hist_add("r=%u PK %umW v=%u i=%u bq=%d/%d/%d", round, cur_mw, vbus_mv, ibus_ma, bmv, bma, btc);
		}
	}

	/*
	 * Log PD & USB type diagnostics once per plug session AND re-read PDOs whenever pd_type
	 * transitions to a non-zero protocol (e.g. 0 -> 11 after PD negotiation finishes).
	 * Fixes ios-log-new11 where edge=true at r=86 (pd=0) locked out pd_caps for r=87 (pd=11).
	 */
	if ((!pd_caps_logged && (pd_type != 0 || edge || round == 0)) ||
	    (pd_type != 0 && pd_type != last_caps_pd_type)) {
		uint32_t d10 = 0, d11 = 0, d1d = 0, d29 = 0, vsns = 0;
		bool o10 = mca_read_u32(MCA_PROP_DIAG_2010, &d10);
		bool o11 = mca_read_u32(MCA_PROP_DIAG_2011, &d11);
		bool o1d = mca_read_u32(MCA_PROP_DIAG_201D, &d1d);
		bool o29 = mca_read_u32(MCA_PROP_DIAG_2029, &d29);
		bool osn = mca_read_u32(MCA_PROP_USB_SNS_VOLT, &vsns);
		pd_caps_logged = true;
		if (pd_type != 0) {
			last_caps_pd_type = pd_type;
		}
		say("soccp: fastchg: usb_diag pd=%u type=%u 2010=%u(%d) 2011=%u(%d) 201d=%u(%d) 2029=%u(%d) vsns=%u(%d) usb=%d/%d/%d\n",
		    pd_type, chg_type, d10, o10, d11, o11, d1d, o1d, d29, o29, vsns / 1000u, osn,
		    qcom_usb_mux_active(), qcom_usb_data_ready(), qcom_usb_mtp_active());
		chg_hist_add("r=%u diag pd=%u type=%u d10=%u d1d=%u d29=%u", round, pd_type, chg_type, d10, d1d, d29);
		soccp_log_pd_caps();
		if (pps5_max_ma > 0 || pps20_max_ma > 0) {
			chg_hist_add("r=%u pps5=%u-%u/%u pps20=%u-%u/%u", round,
			    pps5_min_mv, pps5_max_mv, pps5_max_ma, pps20_min_mv, pps20_max_mv, pps20_max_ma);
		}
	}

	/* Check if sc8585 has already been configured and OVPGATE is active */
	if (cp_active) {
		static unsigned cp_adc_bad;
		uint16_t raw[7] = { 0 };
		uint8_t r0b = 0, r11 = 0;
		int bmv = 0, bma = 0, btc = 0;
		bool bq_ok = hakios_bq_live(&bmv, &bma, &btc);
		bool adc_ok = hakios_cp_read_adc(raw, &r0b, &r11);
		if (!adc_ok) {
			/* Immediate single retry on transient I2C NACK before counting a strike. */
			adc_ok = hakios_cp_read_adc(raw, &r0b, &r11);
		}
		if (!adc_ok) {
			cp_adc_bad++;
		} else {
			cp_adc_bad = 0;
		}
		const char *abort_why = NULL;
		const char *tag = cp_is_4to1 ? "cp4to1" : "cp2to1";
		int cv_bmv = 4350;
		int max_bmv = 4400;
		int max_bma = cp_is_4to1 ? 15000 : 9500;
		uint32_t min_vbus = cp_is_4to1 ? 12000u : 6500u;

		if (bq_ok && btc >= 42) {
			btc_hot_cnt++;
		} else {
			btc_hot_cnt = 0;
		}
		if (bq_ok && bma > 0) {
			uint32_t bq_mw = ((uint32_t)bmv * (uint32_t)bma) / 1000u;
			if (bq_mw >= peak_mw + 1000u) {
				peak_mw = bq_mw;
				chg_hist_add("r=%u PK %umW v=%u bq=%d/%d/%d %s",
				    round, bq_mw, vbus_mv, bmv, bma, btc, cp_is_4to1 ? "4:1" : "2:1");
			}
		}
		if (r11 != 0 || cp_adc_bad >= 2) {
			abort_why = r11 != 0 ? "sc8585 fault/int" : "sc8585 adc lost";
			cp_adc_bad = 0;
		} else if (!adc_ok) {
			/* Single transient ADC read miss with no fault latch: hold steady for 1 round. */
			say("soccp: %s: transient ADC miss (1/2), holding\n", tag);
			return;
		} else if ((r0b & 0x80) == 0) {
			abort_why = "chg_en dropped";
		} else if (!bq_ok || bma >= max_bma || btc >= 45 || btc_hot_cnt >= 2) {
			abort_why = "battery safety";
		} else if (bmv >= max_bmv) {
			abort_why = "cv done";
		} else if (!ok_vbus || vbus_mv < min_vbus) {
			abort_why = "vbus drop";
		} else {
			uint32_t cp_i = (raw[0] < 32768u) ? ((uint32_t)raw[0] * 1875u / 1000u) : 0u;
			chg_live_ibus_ma = (int)(ibus_ma + cp_i);
			if (ok_ibus && (ibus_ma + cp_i) < 300u) {
				if (++cp_stalls >= 3) {
					abort_why = "ibus stall";
				}
			} else {
				cp_stalls = 0;
			}
		}
		if (abort_why != NULL) {
			bool is_cv = strnstr(abort_why, "cv done", 10) != NULL;
			bool fault_exit = !is_cv && (cp_is_4to1 || strnstr(abort_why, "fault", 24) != NULL ||
			    strnstr(abort_why, "safety", 20) != NULL);
			uint32_t safe_mv = fault_exit ? 5000u : 9000u;
			chg_hist_add("r=%u %s_EXIT(%s) v=%u i=%u bq=%d/%d/%d r0b=%#x r11=%#x ->%umV",
			    round, cp_is_4to1 ? "CP4" : "CP", abort_why, vbus_mv, ibus_ma, bmv, bma, btc, r0b, r11, safe_mv);
			say("soccp: %s: EXIT (%s) vbus=%u ibus=%u bq=%d/%d/%d r0b=%#x r11=%#x -> %umV/3A\n",
			    tag, abort_why, vbus_mv, ibus_ma, bmv, bma, btc, r0b, r11, safe_mv);
			(void)hakios_cp_enable(false);
			if (!is_cv) {
				hakios_chg_dump_fault(abort_why);
			}
			if (cp_is_4to1) {
				cp4_blocked = true;
				if (strnstr(abort_why, "fault", 24) != NULL || strnstr(abort_why, "safety", 20) != NULL) {
					cp_blocked = true;
				}
			} else {
				cp_blocked = true;
			}
			cp_active = false;
			cp_is_4to1 = false;
			btc_hot_cnt = 0;
			(void)mca_write_u32(MCA_PROP_USB_ICL, 3000);
			(void)mca_write_u32(MCA_PROP_CHG_CURRENT, 3000);
			last_fcc_ma = 3000;
			(void)mca_write_u32(MCA_PROP_PD_SET_FIXED_VOLT, safe_mv);
			return;
		}

		/*
		 * Total adapter current = PMIC buck ibus_ma + sc8585 IBUS_ADC.
		 * From sc8581.ko cp_get_adc_data (chip_id=4): IBUS_mA = raw[0] * 1875 / 1000.
		 */
		uint32_t cp_ibus_ma = (raw[0] < 32768u) ? ((uint32_t)raw[0] * 1875u / 1000u) : 0u;
		uint32_t eff_ibus_ma = ibus_ma + cp_ibus_ma;
		uint32_t target_ma = cp_is_4to1 ? fastchg_cp4_ma : fastchg_cp_ma;
		uint32_t pps_max_ma = cp_is_4to1 ? pps20_max_ma : pps5_max_ma;
		uint32_t pps_min_mv = cp_is_4to1 ? pps20_min_mv : pps5_min_mv;
		uint32_t pps_max_mv = cp_is_4to1 ? pps20_max_mv : pps5_max_mv;
		uint32_t cp_cap_ma = cp_is_4to1 ? 3900u : 4600u;
		int bma_soft = cp_is_4to1 ? 13500 : 9600;
		int bma_hard = cp_is_4to1 ? 14200 : 10200;
		uint32_t v_step = cp_is_4to1 ? 80u : 40u;

		if (pps_max_ma > 0 && target_ma > pps_max_ma) {
			target_ma = pps_max_ma;
		}
		/* Soft CV taper before max_bmv to avoid abrupt 37W -> 0W cliff. */
		if (bmv >= cv_bmv) {
			uint32_t taper_step = cp_is_4to1 ? 300u : 350u;
			if (cp_ireq_ma > 1500u + taper_step) {
				cp_ireq_ma -= taper_step;
			} else if (cp_ireq_ma > 1500u) {
				cp_ireq_ma = 1500u;
			}
		} else if (eff_ibus_ma + 400 >= cp_ireq_ma && bma < bma_soft && cp_ibus_ma < cp_cap_ma) {
			uint32_t i_step = cp_is_4to1 ? 400u : 500u;
			if (cp_ireq_ma + i_step <= target_ma) {
				cp_ireq_ma += i_step;
			} else if (cp_ireq_ma < target_ma) {
				cp_ireq_ma = target_ma;
			}
		}
		uint32_t vmax = cp_is_4to1 ? ((uint32_t)bmv * 4u + 2400u) : ((uint32_t)bmv * 2u + 1500u);
		uint32_t v_ceil = cp_is_4to1 ? 19800u : 10600u;
		if (vmax > v_ceil) {
			vmax = v_ceil;
		}
		if (pps_max_mv > 0 && vmax > pps_max_mv) {
			vmax = pps_max_mv;
		}
		uint32_t new_v = cp_vreq_mv;
		if (bma > bma_hard || cp_ibus_ma > cp_cap_ma + 100u || eff_ibus_ma > cp_ireq_ma + 200u ||
		    bmv >= cv_bmv + 20) {
			if (new_v >= pps_min_mv + v_step) {
				new_v -= v_step;
			}
		} else if (bmv < cv_bmv && eff_ibus_ma + 250 < cp_ireq_ma && bma < bma_soft &&
		    cp_ibus_ma < cp_cap_ma && new_v + v_step <= vmax) {
			new_v += v_step;
		}
		if (new_v != cp_vreq_mv || round % 2 == 0) {
			bool w = soccp_select_pps(new_v, cp_ireq_ma);
			if (w) {
				cp_vreq_mv = new_v;
			}
		}
		say("soccp: %s: req=%u/%u vbus=%u ibus=%u cp=%u eff=%u bq=%dmV/%dmA/%dC adc=%u,%u,%u,%u,%u,%u r0b=%#x r11=%#x\n",
		    tag, cp_vreq_mv, cp_ireq_ma, vbus_mv, ibus_ma, cp_ibus_ma, eff_ibus_ma, bmv, bma, btc,
		    raw[0], raw[1], raw[2], raw[4], raw[5], raw[6], r0b, r11);
		fastchg_next_poll_ms = 1000;
		return;
	}

	/* Try entering 4:1 PPS charge pump (pdo6: 5-20V/4A, target ~60-68W) first, then fall back to 2:1 (pdo5: ~48W) */
	if ((fastchg_cp4 || fastchg_cp) && !cp_blocked && pd_type == 11 && hakios_chg_ovpgate_on()) {
		int bmv = 0, bma = 0, btc = 0;
		if (hakios_bq_live(&bmv, &bma, &btc) && bmv >= 3200 && bmv < 4300 && btc >= 15 && btc <= 40) {
			bool try4 = fastchg_cp4 && !cp4_blocked && pps20_max_ma >= 3500 && pps20_max_mv >= 19000 &&
			    bmv < 4300 && btc <= 40;
			bool use4 = false;
			bool prepped = false;

			if (try4 && hakios_cp_prep_4to1()) {
				use4 = true;
				prepped = true;
			} else if (fastchg_cp && pps5_max_ma >= 3000 && pps5_max_mv >= 10000 &&
			    vbus_mv < 11000u && hakios_cp_prep_2to1()) {
				use4 = false;
				prepped = true;
			}
			if (prepped) {
				const char *tag = use4 ? "cp4to1" : "cp2to1";
				uint32_t ratio = use4 ? 4u : 2u;
				uint32_t p_min = use4 ? pps20_min_mv : pps5_min_mv;
				uint32_t p_max = use4 ? pps20_max_mv : pps5_max_mv;
				uint32_t v0 = (uint32_t)bmv * ratio + (use4 ? 450u : 600u);
				uint32_t v0_cap = use4 ? 18800u : 9600u;
				if (v0 < p_min) {
					v0 = p_min;
				}
				if (v0 > v0_cap) {
					v0 = v0_cap;
				}
				if (p_max > 0 && v0 > p_max) {
					v0 = p_max;
				}
				uint32_t i0 = use4 ? 1500u : 2500u;
				uint32_t max_i0 = use4 ? pps20_max_ma : pps5_max_ma;
				if (max_i0 > 0 && i0 > max_i0) {
					i0 = max_i0;
				}
				uint32_t lo_tol = use4 ? 400u : 150u;
				uint32_t hi_tol = use4 ? 1500u : 950u;
				uint32_t tgt_mv = (uint32_t)bmv * ratio;
				uint32_t lo_mv = tgt_mv > lo_tol ? tgt_mv - lo_tol : 0u;
				uint32_t hi_mv = tgt_mv + hi_tol;
				(void)mca_write_u32(MCA_PROP_USB_ICL, 1000);
				bool w_pps = soccp_select_pps(v0, i0);
				uint32_t vchk = 0, ichk = 0;
				bool ok_chk = false;

				if (w_pps) {
					/* Poll up to 3.0s so 5V -> 17-18V (4:1) PPS ramps have time to settle; re-send once at 1.5s for 4:1 APDO switches. */
					for (int k = 0; k < 12; k++) {
						delay_for_interval(250, NSEC_PER_MSEC);
						ok_chk = mca_read_u32(MCA_PROP_BUS_VOLT, &vchk);
						(void)mca_read_u32(MCA_PROP_BUS_CURR, &ichk);
						vchk /= 1000u;
						ichk /= 1000u;
						if (ok_chk && (vchk < 3500u || (vchk >= lo_mv && vchk <= hi_mv))) {
							break;
						}
						if (use4 && k == 5) {
							(void)soccp_select_pps(v0, i0);
						}
					}
				}
				say("soccp: %s: pre-pps req=%u/%u -> %d chk ok=%d vbus=%u ibus=%u (%u*vbat=%u)\n",
				    tag, v0, i0, w_pps, ok_chk, vchk, ichk, ratio, tgt_mv);
				if (!(w_pps && ok_chk && vchk >= lo_mv && vchk <= hi_mv)) {
					chg_hist_add("r=%u %s_PRE w=%d o=%d v=%u t=%u req=%u",
					    round, use4 ? "CP4" : "CP", w_pps, ok_chk, vchk, tgt_mv, v0);
				} else if (!hakios_cp_enable(true)) {
					chg_hist_add("r=%u %s_EN_REFUSE v=%u", round, use4 ? "CP4" : "CP", vchk);
					hakios_chg_dump_fault(use4 ? "cp4to1 enable refused" : "cp2to1 enable refused");
				} else {
					uint16_t raw[7] = { 0 };
					uint8_t r0b = 0, r11 = 0;
					uint32_t v2 = 0, i2 = 0;

					delay_for_interval(250, NSEC_PER_MSEC);
					(void)mca_read_u32(MCA_PROP_BUS_VOLT, &v2);
					(void)mca_read_u32(MCA_PROP_BUS_CURR, &i2);
					v2 /= 1000u;
					i2 /= 1000u;
					bool adc_ok = hakios_cp_read_adc(raw, &r0b, &r11);
					uint32_t min_lock = use4 ? 12000u : 6500u;
					if (adc_ok && r11 == 0 && (r0b & 0x80) != 0 && v2 >= min_lock) {
						cp_active = true;
						cp_is_4to1 = use4;
						cp_vreq_mv = v0;
						cp_ireq_ma = i0;
						cp_stalls = 0;
						btc_hot_cnt = 0;
						hv_requested = true;
						chg_hist_add("r=%u %s_LOCK v=%u i=%u r11=%#x", round, use4 ? "CP4" : "CP", v2, i2, r11);
						say("soccp: %s: LOCKED! vbus=%u ibus=%u adc=%u,%u,%u,%u,%u,%u r0b=%#x r11=%#x\n",
						    tag, v2, i2, raw[0], raw[1], raw[2], raw[4], raw[5], raw[6], r0b, r11);
						fastchg_next_poll_ms = 1000;
						return;
					}
					chg_hist_add("r=%u %s_POST v=%u a=%d r0b=%#x r11=%#x",
					    round, use4 ? "CP4" : "CP", v2, adc_ok, r0b, r11);
					say("soccp: %s: post-en abort vbus=%u ibus=%u adc_ok=%d r0b=%#x r11=%#x\n",
					    tag, v2, i2, adc_ok, r0b, r11);
					(void)hakios_cp_enable(false);
					hakios_chg_dump_fault(use4 ? "cp4to1 enable failed" : "cp2to1 enable failed");
				}
				(void)mca_write_u32(MCA_PROP_USB_ICL, 3000);
				(void)mca_write_u32(MCA_PROP_CHG_CURRENT, 3000);
				last_fcc_ma = 3000;
				cp_is_4to1 = false;
				if (use4) {
					uint32_t vdown = 0;
					cp4_blocked = true;
					say("soccp: cp4to1: aborted, stepping back to 5V before trying 2:1\n");
					(void)mca_write_u32(MCA_PROP_PD_SET_FIXED_VOLT, 5000);
					for (int k = 0; k < 6; k++) {
						delay_for_interval(250, NSEC_PER_MSEC);
						if (mca_read_u32(MCA_PROP_BUS_VOLT, &vdown) && (vdown / 1000u) < 11000u) {
							break;
						}
					}
				} else {
					cp_blocked = true;
					say("soccp: cp2to1: aborted, falling back to 9V/3A buck\n");
					(void)mca_write_u32(MCA_PROP_PD_SET_FIXED_VOLT, 9000);
				}
			} else {
				cp_blocked = true;
				chg_hist_add("r=%u CP_PREP_FAIL try4=%d", round, try4);
				say("soccp: cp: prep failed, staying on buck\n");
			}
		}
	}

	/* Unlock USB ICL (<=3000 mA on wall chargers; <=500 mA on PC USB hosts/SDP) and JEITA-guarded buck FCC */
	bool wls_only = wls_attached;
	bool pd_dcp = !wls_only && online != 0 && ok_chg_type && ok_pd_type &&
	    chg_type == 3u && (pd_type == 10u || pd_type == 11u);
	bool pc_usb = !wls_only && soccp_is_pc_usb_host(ok_chg_type, chg_type, ok_pd_type, pd_type);
	__atomic_store_n(&soccp_wls_active, wls_only ? 1u : 0u, __ATOMIC_RELEASE);
	__atomic_store_n(&soccp_pd_dcp_active, pd_dcp ? 1u : 0u, __ATOMIC_RELEASE);
	__atomic_store_n(&soccp_pc_usb_active, pc_usb ? 1u : 0u, __ATOMIC_RELEASE);
	{
		uint32_t want_icl_ma = SOCCP_DEFAULT_ICL_MA;
		uint32_t want_fcc_ma = SOCCP_DEFAULT_FCC_MA;
		int b_mv = 0, b_tc = 0;
		bool batt_ok = hakios_chg_safe_for_hv(&b_mv, &b_tc);
		bool fcc_4a_ok = batt_ok && b_tc >= 15 && b_mv >= 3200 &&
		    ((last_fcc_ma > 3000) ? (b_tc <= 42 && b_mv < 4350) : (b_tc <= 40 && b_mv < 4300));

		PE_parse_boot_argn("soccp_icl", &want_icl_ma, sizeof(want_icl_ma));
		PE_parse_boot_argn("soccp_fcc", &want_fcc_ma, sizeof(want_fcc_ma));
		if (want_icl_ma > 3000) {
			want_icl_ma = 3000;
		}
		if (pc_usb && want_icl_ma > SOCCP_PC_USB_ICL_MA) {
			want_icl_ma = SOCCP_PC_USB_ICL_MA;
		}
		if (want_fcc_ma > 4000) {
			want_fcc_ma = 4000;
		}
		if (!fcc_4a_ok && want_fcc_ma > 3000) {
			want_fcc_ma = 3000;
		}

		bool pd_icl_active = false;
		if (!pc_usb && !wls_only && online != 0 && (pd_type == 10u || pd_type == 11u) &&
		    vbus_mv >= 8000 && !hv_blocked && (pps_max == 0 || fastchg_pps_mv == 0)) {
			/* Fixed 9V PD without PPS APDO: soft-step main buck ICL 1000->1500->2000 mA,
			 * with VBUS sag rollback (-250 mA + 20 rounds hold) and JEITA/CV fallback to 1000.
			 * Strictly gated off PC USB SDP (500 mA) and wireless-only sessions. */
			uint32_t pd_cap = fastchg_pd_icl_ma;
			if (pd_cap > want_icl_ma) {
				pd_cap = want_icl_ma;
			}
			if (pd_cap < 1000) {
				pd_cap = 1000;
			}
			if (pd_icl_cur == 0) {
				pd_icl_cur = (ok_icl && icl_ma >= 1000 && icl_ma <= 2500) ? icl_ma : 1000;
				pd_icl_hold_rounds = 0;
				pd_icl_step_rounds = 0;
			}
			if (vbus_mv < 8000) {
				uint32_t next = (pd_icl_cur > 1000) ? (pd_icl_cur - 250) : 1000;
				if (next < 1000) {
					next = 1000;
				}
				pd_icl_cur = next;
				pd_icl_hold_rounds = 20;
				pd_icl_step_rounds = 0;
				say("soccp: pd icl rollback to %umA (vbus=%u mV)\n", pd_icl_cur, vbus_mv);
			} else if (batt_ok && (b_tc >= 42 || b_mv >= 4380)) {
				if (pd_icl_cur != 1000) {
					pd_icl_cur = 1000;
					pd_icl_hold_rounds = 20;
					pd_icl_step_rounds = 0;
					say("soccp: pd icl rollback to 1000mA (JEITA v=%d mV t=%d C)\n", b_mv, b_tc);
				}
			} else if (pd_icl_hold_rounds > 0) {
				pd_icl_hold_rounds--;
			} else if (pd_icl_cur < pd_cap) {
				if (++pd_icl_step_rounds >= 2) {
					pd_icl_step_rounds = 0;
					uint32_t next = pd_icl_cur + 500;
					if (next > pd_cap) {
						next = pd_cap;
					}
					if (next > pd_icl_cur) {
						pd_icl_cur = next;
						say("soccp: pd icl step up to %umA (target=%u vbus=%u mV)\n",
						    pd_icl_cur, pd_cap, vbus_mv);
					}
				}
			}
			want_icl_ma = pd_icl_cur;
			pd_icl_active = true;
		}

		bool pc_changed = (pc_usb != last_pc_usb);
		bool pc_force_write = (edge || round == 0 || pc_changed);
		if (pc_changed || !online) {
			icl_writes = 0;
		}
		bool need_icl = !wls_only && want_icl_ma > 0 &&
		    (pc_usb
		        ? (pc_force_write || (ok_icl && icl_ma > want_icl_ma + 50u))
		        : (ok_icl && (pc_force_write || (pd_icl_active
		            ? (icl_ma + 50u < want_icl_ma && icl_writes < 16)
		            : (icl_ma < 2500 && icl_writes < 3)))));
		bool need_fcc = want_fcc_ma > 0 &&
		    (edge || round == 0 || want_fcc_ma != last_fcc_ma);

		if (need_icl || need_fcc) {
			bool w_icl = need_icl ? mca_write_u32(MCA_PROP_USB_ICL, want_icl_ma) : false;
			bool w_fcc = need_fcc ? mca_write_u32(MCA_PROP_CHG_CURRENT, want_fcc_ma) : false;
			uint32_t fcc_rb = 0;
			bool ok_frb = false;

			if (need_icl && !pc_usb) {
				icl_writes++;
			}
			if (w_fcc) {
				last_fcc_ma = want_fcc_ma;
				fcc_fails = 0;
				ok_frb = mca_read_u32(MCA_PROP_CHG_CURRENT, &fcc_rb);
			} else if (need_fcc && ++fcc_fails >= 3) {
				last_fcc_ma = want_fcc_ma;
			}
			say("soccp: fastchg: %s icl=%d(->%u was %u) fcc=%d(->%u rb=%u[%d] v=%d t=%d type=%u pd=%u usb=%d/%d/%d)\n",
			    w_icl ? (pc_usb ? "pc-usb-limit" : (pd_icl_active ? "pd-icl" : "unlock")) : "no-icl",
			    w_icl, want_icl_ma, icl_ma, w_fcc, want_fcc_ma, fcc_rb, ok_frb, b_mv, b_tc, chg_type, pd_type,
			    qcom_usb_mux_active(), qcom_usb_data_ready(), qcom_usb_mtp_active());
		}
		if (pc_changed && pc_usb) {
			/* USB-C laptop may have negotiated PD/CP before the USB data role was detected:
			 * fall back to 5V and stop the charge pump so it cannot bypass the 500 mA ICL. */
			if (cp_active) {
				(void)hakios_cp_enable(false);
				cp_active = false;
				chg_hist_add("r=%u pc_usb cp_off", round);
			}
			if (hv_requested) {
				(void)mca_write_u32(MCA_PROP_PD_SET_FIXED_VOLT, 5000);
				hv_requested = false;
				chg_hist_add("r=%u pc_usb pd5v", round);
			}
			qc12_active = false;
			qc_requested = false;
		}
		last_pc_usb = pc_usb;
	}

	/* Phase 2/3 gated HV PD/PPS handshake: supports Fixed PD (pd_type=10) & PD+PPS (pd_type=11). */
	if (!pc_usb && !wls_only && !hv_blocked && (pd_type == 10u || pd_type == 11u) && vbus_mv >= 4000 && vbus_mv < 7500) {
		uint32_t target_mv = fastchg_pps_mv ? fastchg_pps_mv : (fastchg_9v ? 9000u : 0u);
		if (pps_max == 0) {
			(void)mca_read_u32(MCA_PROP_PD_PPS_APDO_MAX, &pps_max);
		}
		if (target_mv == 0 && pps_max > 0) {
			/* Safe low-voltage PPS (5.8V) needs no HV OVP gate switch */
			uint32_t pps_req = ((5800u / 20u) << 16) | (fastchg_pps_ma / 50u);
			bool w_pd = mca_write_u32(MCA_PROP_PD_SELECT_PPS, pps_req);
			say("soccp: fastchg: request PPS 5800 mV/%u mA -> %d\n", fastchg_pps_ma, w_pd);
		} else if (target_mv >= 7500) {
			int b_mv = 0, b_ma = 0, b_tc = 0;
			bool gate_on = hakios_chg_ovpgate_on();
			bool batt_ok = hakios_bq_live(&b_mv, &b_ma, &b_tc)
			    ? (b_mv >= 3200 && b_mv < 4420 && b_tc >= 5 && b_tc <= 43)
			    : hakios_chg_safe_for_hv(&b_mv, &b_tc);
			if (!gate_on) {
				if (round <= 3 || edge) {
					say("soccp: fastchg: HV %u mV deferred (sc8585 OVPGATE/VUSB_OVP 14V not confirmed)\n",
					    target_mv);
				}
			} else if (!batt_ok) {
				if (round <= 3 || edge) {
					say("soccp: fastchg: HV %u mV deferred (battery safety check: v=%d mV t=%d C)\n",
					    target_mv, b_mv, b_tc);
				}
			} else if (pps_max > 0 && fastchg_pps_mv >= 5000) {
				/* 2:1 CP needs >= 2*Vbat + headroom (9606-9726 mV at 4.2 V vbat);
				 * request the exact dynamic PPS voltage within the APDO ceiling. */
				uint32_t dyn_mv = (b_mv > 0) ? (uint32_t)(b_mv * 2 + 1200) : target_mv;
				if (dyn_mv < 8800) { dyn_mv = 8800; }
				if (dyn_mv > fastchg_pps_mv) { dyn_mv = fastchg_pps_mv; }
				if (dyn_mv > 10500) { dyn_mv = 10500; }
				uint32_t pps_ma = fastchg_pps_ma;
				if (b_mv >= 4350 || b_tc >= 40) {
					if (pps_ma > 2000) { pps_ma = 2000; }
				}
				uint32_t pps_req = ((dyn_mv / 20u) << 16) | (pps_ma / 50u);
				bool w_pd = mca_write_u32(MCA_PROP_PD_SELECT_PPS, pps_req);
				hv_requested = w_pd;
				say("soccp: fastchg: request PPS %u mV/%u mA (v=%d mV t=%d C) -> %d\n",
				    dyn_mv, pps_ma, b_mv, b_tc, w_pd);
			} else if (fastchg_9v) {
				bool w_pd = mca_write_u32(MCA_PROP_PD_SET_FIXED_VOLT, 9000);
				hv_requested = w_pd;
				say("soccp: fastchg: request Fixed PD 9V (v=%d mV t=%d C) -> %d\n",
				    b_mv, b_tc, w_pd);
				if (w_pd) {
					uint32_t vchk = 0, ichk = 0;
					bool ok_chk = false;
					uint32_t vchk_mv = 0, ichk_ma = 0;
					/* Fast early-exit polling (250 ms x 10 = 2.5 s max) */
					for (int k = 0; k < 10; k++) {
						delay_for_interval(250, NSEC_PER_MSEC);
						ok_chk = mca_read_u32(MCA_PROP_BUS_VOLT, &vchk);
						(void)mca_read_u32(MCA_PROP_BUS_CURR, &ichk);
						vchk_mv = vchk / 1000u;
						ichk_ma = ichk / 1000u;
						if (ok_chk && (vchk_mv < 3500 || vchk_mv >= 7500)) {
							break;
						}
					}
					say("soccp: fastchg: 9V check ok=%d vbus=%u mV ibus=%u mA\n",
					    ok_chk, vchk_mv, ichk_ma);
					if (ok_chk && vchk_mv < 3500) {
						bool rb = mca_write_u32(MCA_PROP_PD_SET_FIXED_VOLT, 5000);
						hv_requested = false;
						hv_blocked = true;
						say("soccp: fastchg: 9V caused VBUS collapse (%u mV); rolled back to 5V (%d) [blocked until unplug]\n",
						    vchk_mv, rb);
						hakios_chg_dump_fault("9V VBUS collapse");
					} else if (ok_chk && vchk_mv >= 7500) {
						chg_hist_add("r=%u PD9V_LOCKED v=%u i=%u", round, vchk_mv, ichk_ma);
						say("soccp: fastchg: 9V LOCKED! vbus=%u mV ibus=%u mA\n",
						    vchk_mv, ichk_ma);
						hakios_chg_dump_fault("9V locked snapshot");
						fastchg_next_poll_ms = 3000;
					} else {
						hv_requested = false;
						hv_blocked = true;
						chg_hist_add("r=%u PD9V_NO_SW v=%u", round, vchk_mv);
						say("soccp: fastchg: 9V did not switch (ok=%d vbus=%u mV); stopping retries until unplug\n",
						    ok_chk, vchk_mv);
					}
				}
			}
		}
	} else if (!pc_usb && fastchg_qc && !qc_blocked && !edge && !wls_seen && online != 0 && pd_type != 10u && pd_type != 11u && vbus_mv >= 4000 && vbus_mv < 7500) {
		/* Xiaomi USB-A 45W (MDY-10-EX) / QC / HVDCP 9V attempt via MCA_PROP_QC_VOLT (0x2013) */
		int b_mv = 0, b_ma = 0, b_tc = 0;
		bool gate_on = hakios_chg_ovpgate_on();
		bool batt_ok = hakios_bq_live(&b_mv, &b_ma, &b_tc)
		    ? (b_mv >= 3200 && b_mv < 4420 && b_tc >= 5 && b_tc <= 43)
		    : hakios_chg_safe_for_hv(&b_mv, &b_tc);
		if (!gate_on) {
			chg_hist_add("r=%u QC9V_defer no_ovpgate", round);
			say("soccp: fastchg: QC 9V deferred (sc8585 OVPGATE/VUSB_OVP 14V not confirmed)\n");
		} else if (!batt_ok) {
			chg_hist_add("r=%u QC9V_defer batt v=%d t=%d", round, b_mv, b_tc);
			say("soccp: fastchg: QC 9V deferred (battery safety: v=%d t=%d)\n", b_mv, b_tc);
		} else {
			bool w_qc = mca_write_u32(MCA_PROP_QC_VOLT, 9000);
			uint32_t vchk = 0, ichk = 0;
			bool ok_chk = false;
			uint32_t vchk_mv = 0, ichk_ma = 0;

			say("soccp: fastchg: request QC 9V (0x2013, pd=%u type=%u v=%d t=%d) -> %d\n",
			    pd_type, chg_type, b_mv, b_tc, w_qc);
			if (w_qc) {
				qc_requested = true;
				for (int k = 0; k < 10; k++) {
					delay_for_interval(250, NSEC_PER_MSEC);
					ok_chk = mca_read_u32(MCA_PROP_BUS_VOLT, &vchk);
					(void)mca_read_u32(MCA_PROP_BUS_CURR, &ichk);
					vchk_mv = vchk / 1000u;
					ichk_ma = ichk / 1000u;
					if (ok_chk && (vchk_mv < 3500 || vchk_mv >= 7500)) {
						break;
					}
				}
				say("soccp: fastchg: QC 9V check ok=%d vbus=%u mV ibus=%u mA\n",
				    ok_chk, vchk_mv, ichk_ma);
				if (ok_chk && vchk_mv < 3500) {
					bool rb = mca_write_u32(MCA_PROP_QC_VOLT, 5000);
					qc_requested = false;
					qc_blocked = true;
					chg_hist_add("r=%u QC9V_COLLAPSE v=%u rb=%d", round, vchk_mv, rb);
					say("soccp: fastchg: QC 9V collapsed (%u mV); rolled back to 5V (%d)\n", vchk_mv, rb);
					hakios_chg_dump_fault("QC 9V VBUS collapse");
				} else if (ok_chk && vchk_mv >= 7500) {
					chg_hist_add("r=%u QC9V_LOCKED v=%u i=%u", round, vchk_mv, ichk_ma);
					say("soccp: fastchg: QC 9V LOCKED! vbus=%u mV ibus=%u mA\n", vchk_mv, ichk_ma);
					hakios_chg_dump_fault("QC 9V locked snapshot");
					fastchg_next_poll_ms = 3000;
				} else {
					qc_requested = false;
					qc_blocked = true;
					chg_hist_add("r=%u QC9V_NO_SW v=%u", round, vchk_mv);
					say("soccp: fastchg: QC 9V did not switch (ok=%d vbus=%u mV); stopping retries until unplug\n",
					    ok_chk, vchk_mv);
				}
			} else {
				qc_blocked = true;
				chg_hist_add("r=%u QC9V_WRITE_FAIL", round);
			}
		}
	} else if (fastchg_qc12 && qc_requested && !qc12_tried && pd_type != 10u && pd_type != 11u &&
	    chg_type == 4 && vbus_mv >= 7500 && vbus_mv < 10000) {
		/* Safe 1-shot QC 12V probe (2V below sc8585 VUSB_OVP=14V), auto-rollback to 9V on drop */
		int b_mv = 0, b_ma = 0, b_tc = 0;
		bool gate_on = hakios_chg_ovpgate_on();
		bool batt_live = hakios_bq_live(&b_mv, &b_ma, &b_tc);
		bool batt_ok = batt_live
		    ? (b_mv >= 3200 && b_mv < 4420 && b_tc >= 5 && b_tc <= 43)
		    : hakios_chg_safe_for_hv(&b_mv, &b_tc);
		if (gate_on && batt_ok && b_mv < 4300 && b_tc <= 40) {
			bool w12 = mca_write_u32(MCA_PROP_QC_VOLT, 12000);
			uint32_t vchk = 0, ichk = 0;
			bool ok_chk = false;
			uint32_t vchk_mv = 0, ichk_ma = 0;

			qc12_tried = true;
			say("soccp: fastchg: probe QC 12V (0x2013, type=%u v=%d t=%d live=%d) -> %d\n",
			    chg_type, b_mv, b_tc, batt_live, w12);
			if (w12) {
				for (int k = 0; k < 8; k++) {
					delay_for_interval(250, NSEC_PER_MSEC);
					ok_chk = mca_read_u32(MCA_PROP_BUS_VOLT, &vchk);
					(void)mca_read_u32(MCA_PROP_BUS_CURR, &ichk);
					vchk_mv = vchk / 1000u;
					ichk_ma = ichk / 1000u;
					if (ok_chk && (vchk_mv < 7000 || vchk_mv >= 10500)) {
						break;
					}
				}
				if (ok_chk && vchk_mv < 7000) {
					bool rb = mca_write_u32(MCA_PROP_QC_VOLT, 9000);
					chg_hist_add("r=%u QC12_DROP v=%u rb=%d", round, vchk_mv, rb);
					say("soccp: fastchg: QC 12V dropped (%u mV); rolled back to 9V (%d)\n", vchk_mv, rb);
				} else if (ok_chk && vchk_mv >= 10500) {
					qc12_active = true;
					chg_hist_add("r=%u QC12_LOCK v=%u i=%u", round, vchk_mv, ichk_ma);
					say("soccp: fastchg: QC 12V LOCKED! vbus=%u mV ibus=%u mA\n", vchk_mv, ichk_ma);
					hakios_chg_dump_fault("QC 12V locked snapshot");
				} else {
					bool rb = mca_write_u32(MCA_PROP_QC_VOLT, 9000);
					chg_hist_add("r=%u QC12_NO_SW v=%u rb=%d", round, vchk_mv, rb);
					say("soccp: fastchg: QC 12V did not switch (v=%u mV); staying at 9V (%d)\n", vchk_mv, rb);
				}
			} else {
				chg_hist_add("r=%u QC12_WRITE_FAIL", round);
			}
		} else if (!qc12_defer_logged) {
			qc12_defer_logged = true;
			chg_hist_add("r=%u QC12_defer g=%d v=%d t=%d live=%d", round, gate_on, b_mv, b_tc, batt_live);
			say("soccp: fastchg: QC 12V deferred (gate=%d v=%d mV t=%d C live=%d)\n",
			    gate_on, b_mv, b_tc, batt_live);
		}
		fastchg_next_poll_ms = 3000;
	} else if (qc12_active) {
		/* Monitor active QC 12V session and step back to 9V on high voltage/temp or drop */
		int b_mv = 0, b_ma = 0, b_tc = 0;
		bool batt_live = hakios_bq_live(&b_mv, &b_ma, &b_tc);
		bool batt_safe = batt_live
		    ? (b_mv < 4350 && b_tc <= 42)
		    : hakios_chg_safe_for_hv(&b_mv, &b_tc);
		if (!batt_safe || !ok_vbus || vbus_mv < 7000) {
			bool rb = mca_write_u32(MCA_PROP_QC_VOLT, 9000);
			qc12_active = false;
			chg_hist_add("r=%u QC12_EXIT v=%u b=%d t=%d rb=%d", round, vbus_mv, b_mv, b_tc, rb);
			say("soccp: fastchg: QC 12V exit -> 9V (vbus=%u bq=%d/%d rb=%d)\n",
			    vbus_mv, b_mv, b_tc, rb);
		}
		fastchg_next_poll_ms = 3000;
	} else if (!wls_seen && pd_type != 0 && (vbus_mv >= 7500 || (pd_type != 10u && pd_type != 11u && qc_blocked))) {
		fastchg_next_poll_ms = 3000;
	}
	if (wls_attached && (int32_t)pack_ibat > 0 && fastchg_next_poll_ms > 500) {
		fastchg_next_poll_ms = 500;
	}
}

static bool
soccp_glink_rpc_seq(uint32_t owner, uint32_t opcode, bool check_mca_seq, uint32_t prop_id, uint32_t seq,
    const void *tx, uint32_t tx_len, void *rx, uint32_t rx_cap, uint32_t *rx_len_out)
{
	uint32_t before;

	lck_mtx_lock(&battmgr_lock);
	before = os_atomic_load(&battmgr.answers, acquire);
	lck_mtx_unlock(&battmgr_lock);

	if (!glink_send_pmic(tx, tx_len)) {
		return false;
	}
	for (unsigned ms = 0; ms < 1000; ms++) {
		if (os_atomic_load(&battmgr.answers, acquire) != before) {
			bool match = false;
			uint32_t n = 0;

			lck_mtx_lock(&battmgr_lock);
			before = os_atomic_load(&battmgr.answers, acquire);
			if (battmgr.owner == owner && battmgr.opcode == opcode) {
				if (!check_mca_seq) {
					match = true;
				} else if (battmgr.length >= 24) {
					uint32_t hdr[6];

					memcpy(hdr, battmgr.rx_buf, sizeof(hdr));
					match = (hdr[0] == owner && hdr[1] == BATTMGR_REQUEST &&
					    hdr[2] == opcode && hdr[3] == prop_id && hdr[5] == seq);
				}
			}
			if (match) {
				n = battmgr.length;
				if (rx != NULL && rx_cap > 0) {
					uint32_t c = n < rx_cap ? n : rx_cap;
					if (c > sizeof(battmgr.rx_buf)) {
						c = sizeof(battmgr.rx_buf);
					}
					memcpy(rx, battmgr.rx_buf, c);
				}
			}
			lck_mtx_unlock(&battmgr_lock);
			if (!match) {
				continue;
			}
			if (rx_len_out != NULL) {
				*rx_len_out = n;
			}
			return true;
		}
		delay_for_interval(1, NSEC_PER_MSEC);
	}
	return false;
}

static bool
battmgr_get(uint32_t opcode, uint32_t property, uint32_t *value)
{
	struct battmgr_message q = { BATTMGR_OWNER, BATTMGR_REQUEST, opcode, { 0, property, 0 } };
	uint32_t before = os_atomic_load(&battmgr.answers, acquire);

	/* read-only probe: never a SET opcode (0x31 / 0x33 / 0x35) */
	if (opcode != BATTMGR_BATTERY_GET && opcode != BATTMGR_USB_GET && opcode != BATTMGR_WLS_GET) {
		return false;
	}

	if (!glink_send_pmic(&q, sizeof(q))) {
		return false;
	}
	for (unsigned ms = 0; ms < 1000; ms++) {
		if (os_atomic_load(&battmgr.answers, acquire) != before) {
			if (battmgr.owner != BATTMGR_OWNER || battmgr.opcode != opcode ||
			    battmgr.property != property || battmgr.length < sizeof(struct battmgr_message)) {
				before = battmgr.answers;
				continue;
			}
			if (battmgr.result != 0) {
				return false;
			}
			*value = battmgr.value;
			return true;
		}
		delay_for_interval(1, NSEC_PER_MSEC);
	}
	return false;
}

static bool
battmgr_set(uint32_t opcode, uint32_t property, uint32_t value)
{
	struct battmgr_message q = { BATTMGR_OWNER, BATTMGR_REQUEST, opcode, { 0, property, value } };
	uint32_t before = os_atomic_load(&battmgr.answers, acquire);

	/* Only allow setting USB_INPUT_CURR_LIMIT via BATTMGR_USB_SET */
	if (opcode != BATTMGR_USB_SET || property != USB_INPUT_CURR_LIMIT) {
		return false;
	}
	if (!glink_send_pmic(&q, sizeof(q))) {
		return false;
	}
	for (unsigned ms = 0; ms < 1000; ms++) {
		if (os_atomic_load(&battmgr.answers, acquire) != before) {
			if (battmgr.owner != BATTMGR_OWNER || battmgr.opcode != opcode ||
			    battmgr.property != property || battmgr.length < sizeof(struct battmgr_message)) {
				before = battmgr.answers;
				continue;
			}
			return battmgr.result == 0;
		}
		delay_for_interval(1, NSEC_PER_MSEC);
	}
	return false;
}

/*
 * Ported from nx789j redwood_adsp.c (battmgr_input_limit):
 * Unlock firmware's conservative 500 mA USB input current limit via BATTMGR_USB_SET(USB_INPUT_CURR_LIMIT),
 * with VBUS sag backoff (< 4.4 V falls back to 500 mA) and refusal guard.
 */
static void
soccp_input_limit(uint32_t usb_icl, uint32_t usb_volt, bool ext_now)
{
	static uint32_t wanted_ma = ~0u;
	static bool backed_off;
	static unsigned refused, writes;
	uint32_t want_ua;

	if (wanted_ma == ~0u) {
		wanted_ma = SOCCP_DEFAULT_ICL_MA;
		PE_parse_boot_argn("soccp_icl", &wanted_ma, sizeof(wanted_ma));
		if (wanted_ma > 3000) {
			wanted_ma = 3000;
		}
	}
	if (wanted_ma == 0 || refused >= 3) {
		return;
	}
	if (!ext_now) {
		backed_off = false;
		refused = 0;
		return;
	}
	bool usb_host = soccp_usb_host_connected();
	if (__atomic_load_n(&soccp_wls_active, __ATOMIC_ACQUIRE) != 0u) {
		/* Pure wireless charging: never write USB_INPUT_CURR_LIMIT over WLS_ICL soft-stepping,
		 * regardless of stale Type-C mux/MTP state. */
		return;
	}
	bool pd_dcp = __atomic_load_n(&soccp_pd_dcp_active, __ATOMIC_ACQUIRE) != 0u;
	bool pc_usb = (!pd_dcp && usb_host) ||
	    (__atomic_load_n(&soccp_pc_usb_active, __ATOMIC_ACQUIRE) != 0u);
	if (usb_volt > 0 && usb_volt < 4400000 && usb_icl >= 1500000 && !backed_off) {
		backed_off = true;
		say("soccp: battmgr: VBUS sagged to %u uV under %u uA; backing off to 500 mA\n", usb_volt, usb_icl);
	}
	uint32_t eff_ma = (backed_off || pc_usb)
	    ? (wanted_ma < SOCCP_PC_USB_ICL_MA ? wanted_ma : SOCCP_PC_USB_ICL_MA)
	    : wanted_ma;
	want_ua = eff_ma * 1000u;
	if (usb_icl + 25000 >= want_ua && usb_icl <= want_ua + 25000) {
		return;
	}
	bool ok = battmgr_set(BATTMGR_USB_SET, USB_INPUT_CURR_LIMIT, want_ua);
	uint32_t now = 0;
	(void)battmgr_get(BATTMGR_USB_GET, USB_INPUT_CURR_LIMIT, &now);
	if (!ok || now + 25000 < want_ua || now > want_ua + 25000) {
		refused++;
	}
	if (writes++ < 6 || refused >= 3) {
		say("soccp: battmgr: USB ICL %u -> %u uA: %s (now %u uA)%s\n", usb_icl, want_ua,
		    ok ? "ok" : "FAIL", now, refused >= 3 ? " [stopped asking]" : "");
	}
}

static void
soccp_link_thread(__unused void *param, __unused wait_result_t result)
{
	for (;;) {
		lck_mtx_lock(&glink_lock);
		glink_pump();
		lck_mtx_unlock(&glink_lock);
		delay_for_interval(5, NSEC_PER_MSEC);
	}
}

static void
soccp_battmgr_thread(__unused void *param, __unused wait_result_t result)
{
	char name[40];
	uint32_t sz;

	for (unsigned ms = 0; ms < 5000 && !glink.agreed; ms += 10) {
		delay_for_interval(10, NSEC_PER_MSEC);
	}
	if (!glink.agreed) {
		say("soccp: GLINK version not agreed within 5 s; probing open anyway\n");
	}
	lck_mtx_lock(&glink_lock);
	if (!glink.pmic.asked) {
		sz = (uint32_t)strlen(glink.pmic.name) + 1;
		bzero(name, sizeof(name));
		strlcpy(name, glink.pmic.name, sizeof(name));
		glink_say(GLINK_OPEN, glink.pmic.ours, sz, name, (sz + 7) & ~7u);
		glink.pmic.asked = true;
	}
	lck_mtx_unlock(&glink_lock);

	for (unsigned ms = 0; ms < 10000 && !glink.pmic.open; ms += 10) {
		delay_for_interval(10, NSEC_PER_MSEC);
	}
	if (!glink.pmic.open) {
		say("soccp: \"%s\" did not open within 10 s (theirs %u, ack %d)\n",
		    glink.pmic.name, glink.pmic.theirs, glink.pmic.acknowledged);
		thread_terminate(current_thread());
	}

	if (soccp_mode >= 2) {
		uint32_t req16[4] = { BATTMGR_OWNER, BATTMGR_REQUEST, 0, 0 };
		uint32_t usbc_req[16] = { 0 };
		uint32_t resp[24] = { 0 };
		uint32_t rlen = 0;

		req16[2] = BATTMGR_GET_PRESENT_OP;
		if (soccp_glink_rpc(BATTMGR_OWNER, BATTMGR_GET_PRESENT_OP, req16, 16, resp, sizeof(resp), &rlen)) {
			say("soccp: op 0x0 len %u: %#x\n", rlen, resp[3]);
		}
		req16[2] = BATTMGR_INIT_OP;
		if (soccp_glink_rpc(BATTMGR_OWNER, BATTMGR_INIT_OP, req16, 12, resp, sizeof(resp), &rlen)) {
			say("soccp: op 0x47 len %u: %#x\n", rlen, resp[3]);
		}
		req16[2] = BATTMGR_GET_INFO_OP;
		if (soccp_glink_rpc(BATTMGR_OWNER, BATTMGR_GET_INFO_OP, req16, 16, resp, sizeof(resp), &rlen)) {
			say("soccp: op 0x9 len %u: %u %u %u %u %u %u\n",
			    rlen, resp[3], resp[4], resp[5], resp[6], resp[7], resp[8]);
		}
		req16[2] = BATTMGR_GET_STATUS_OP;
		if (soccp_glink_rpc(BATTMGR_OWNER, BATTMGR_GET_STATUS_OP, req16, 16, resp, sizeof(resp), &rlen)) {
			say("soccp: op 0x1 len %u: %u %u %d %u %u %u %u\n",
			    rlen, resp[3], resp[4], (int32_t)resp[5], resp[6], resp[7], resp[8], resp[9]);
		}
		usbc_req[0] = PMIC_GLINK_OWNER_USBC;
		usbc_req[1] = BATTMGR_REQUEST;
		usbc_req[2] = USBC_STATUS_READ_OP;
		if (soccp_glink_rpc(PMIC_GLINK_OWNER_USBC, USBC_STATUS_READ_OP, usbc_req, 48, resp, sizeof(resp), &rlen)) {
			say("soccp: usbc 0x14 len %u: %#x %#x %#x %#x %#x %#x\n",
			    rlen, resp[3], resp[4], resp[5], resp[6], resp[7], resp[8]);
		}
		usbc_req[2] = USBC_UCSI_READ_OP;
		if (soccp_glink_rpc(PMIC_GLINK_OWNER_USBC, USBC_UCSI_READ_OP, usbc_req, 64, resp, sizeof(resp), &rlen)) {
			say("soccp: ucsi 0x11 len %u: %#x %#x %#x %#x\n",
			    rlen, resp[3], resp[4], resp[5], resp[6]);
		}
		for (uint32_t p = 0; p < 32; p++) {
			uint32_t v = 0;
			bool ok = battmgr_get(BATTMGR_BATTERY_GET, p, &v);

			say("soccp: battmgr: BATT[%u]: %s %u (%d)\n", p, ok ? "ok" : "NO", v, (int)v);
		}
		for (uint32_t p = 0; p < 16; p++) {
			uint32_t v = 0;
			bool ok = battmgr_get(BATTMGR_USB_GET, p, &v);

			say("soccp: battmgr: USB[%u]: %s %u (%d)\n", p, ok ? "ok" : "NO", v, (int)v);
		}
		for (uint32_t p = 0; p < 16; p++) {
			uint32_t v = 0;
			bool ok = battmgr_get(BATTMGR_WLS_GET, p, &v);

			say("soccp: battmgr: WLS[%u]: %s %u (%d)\n", p, ok ? "ok" : "NO", v, (int)v);
		}
	}

	for (unsigned round = 0;; round++) {
		struct hakios_battery_state b = { .size = sizeof(b) };
		uint32_t capacity = 0, status = 0, present = 0, volt = 0, curr = 0, temp = 0;
		uint32_t usb = 0, usb_type = 0, usb_volt = 0, usb_curr = 0;
		uint32_t usb_vmax = 0, usb_cmax = 0, usb_icl = 0, usb_adap = 0, usb_real = 0;
		uint32_t wls = 0, wls_type = 0, wls_volt = 0, wls_curr = 0;
		uint32_t charge = 0;
		static uint32_t full, design, cycles;
		uint32_t req16[4] = { BATTMGR_OWNER, BATTMGR_REQUEST, BATTMGR_GET_STATUS_OP, 0 };
		uint32_t st[12] = { 0 };
		uint32_t rlen = 0;

		if (full == 0 || round % 30 == 0) {
			uint32_t info_req[4] = { BATTMGR_OWNER, BATTMGR_REQUEST, BATTMGR_GET_INFO_OP, 0 };
			uint32_t info[16] = { 0 };
			uint32_t ilen = 0;

			if (soccp_glink_rpc(BATTMGR_OWNER, BATTMGR_GET_INFO_OP, info_req, 16, info, sizeof(info), &ilen) &&
			    ilen >= 24 && info[5] > 0) {
				full = info[5];
			}
		}

		bool bulk_ok = soccp_glink_rpc(BATTMGR_OWNER, BATTMGR_GET_STATUS_OP, req16, 16, st, sizeof(st), &rlen) &&
		    rlen >= 40;
		bool good = !bulk_ok &&
		    battmgr_get(BATTMGR_BATTERY_GET, BATT_CAPACITY, &capacity) &&
		    battmgr_get(BATTMGR_BATTERY_GET, BATT_STATUS, &status) &&
		    battmgr_get(BATTMGR_BATTERY_GET, BATT_PRESENT, &present) &&
		    battmgr_get(BATTMGR_BATTERY_GET, BATT_VOLT_NOW, &volt) &&
		    battmgr_get(BATTMGR_BATTERY_GET, BATT_CURR_NOW, &curr) &&
		    battmgr_get(BATTMGR_BATTERY_GET, BATT_TEMP, &temp) &&
		    battmgr_get(BATTMGR_USB_GET, USB_ONLINE, &usb);

		if (bulk_ok && st[6] >= 2500 && st[6] <= 5500 && full >= 1000) {
			uint32_t rem = st[4];
			int32_t rate = (int32_t)st[5];
			uint32_t v_mv = st[6];
			uint32_t t_dk = st[9];

			(void)battmgr_get(BATTMGR_BATTERY_GET, BATT_STATUS, &present);
			(void)battmgr_get(BATTMGR_WLS_GET, WLS_ONLINE, &wls);
			(void)battmgr_get(BATTMGR_USB_GET, USB_ONLINE, &usb);
			(void)battmgr_get(BATTMGR_USB_GET, USB_INPUT_CURR_LIMIT, &usb_icl);
			(void)battmgr_get(BATTMGR_USB_GET, USB_VOLT_NOW, &usb_volt);
			soccp_input_limit(usb_icl, usb_volt, usb != 0);

			b.percent_hundredths = (int32_t)((uint64_t)rem * 10000ULL / full);
			b.voltage_uv = (int32_t)(v_mv * 1000U);
			b.current_ua = (v_mv > 0) ? (int32_t)((int64_t)rate * 1000000LL / (int64_t)v_mv) : 0;
			b.temperature_hundredths = (int32_t)t_dk * 10 - 27315;
			b.present = (present != 0 || v_mv > 2000);
			b.external = (usb != 0 || wls != 0 || st[3] != 0);
			b.status = (int32_t)st[3];
			b.charge_uah = (int32_t)rem;
			b.full_uah = (int32_t)full;
			hakios_battery_report(&b);
			if (round < 3 || round % 12 == 0) {
				say("soccp: bulk soc=%d.%02d%% v=%u mV i=%d uA t=%d.%02d C st=%u full=%u usb=%u wls=%u\n",
				    b.percent_hundredths / 100, b.percent_hundredths % 100,
				    v_mv, b.current_ua,
				    b.temperature_hundredths / 100,
				    (b.temperature_hundredths < 0 ? -b.temperature_hundredths : b.temperature_hundredths) % 100,
				    st[3], full, usb, wls);
			}
		} else if (good) {
			(void)battmgr_get(BATTMGR_BATTERY_GET, BATT_CHG_COUNTER, &charge);
			(void)battmgr_get(BATTMGR_WLS_GET, WLS_ONLINE, &wls);
			if (usb) {
				(void)battmgr_get(BATTMGR_USB_GET, USB_TYPE, &usb_type);
				(void)battmgr_get(BATTMGR_USB_GET, USB_VOLT_NOW, &usb_volt);
				(void)battmgr_get(BATTMGR_USB_GET, USB_VOLT_MAX, &usb_vmax);
				(void)battmgr_get(BATTMGR_USB_GET, USB_CURR_NOW, &usb_curr);
				(void)battmgr_get(BATTMGR_USB_GET, USB_CURR_MAX, &usb_cmax);
				(void)battmgr_get(BATTMGR_USB_GET, USB_INPUT_CURR_LIMIT, &usb_icl);
				(void)battmgr_get(BATTMGR_USB_GET, USB_ADAP_TYPE, &usb_adap);
				(void)battmgr_get(BATTMGR_USB_GET, USB_REAL_TYPE, &usb_real);
				soccp_input_limit(usb_icl, usb_volt, true);
			} else {
				soccp_input_limit(0, 0, false);
			}
			if (wls) {
				(void)battmgr_get(BATTMGR_WLS_GET, WLS_TYPE, &wls_type);
				(void)battmgr_get(BATTMGR_WLS_GET, WLS_VOLT_NOW, &wls_volt);
				(void)battmgr_get(BATTMGR_WLS_GET, WLS_CURR_NOW, &wls_curr);
			}
			if (round % 30 == 0 || full == 0) {
				(void)battmgr_get(BATTMGR_BATTERY_GET, BATT_CHG_FULL, &full);
				(void)battmgr_get(BATTMGR_BATTERY_GET, BATT_CHG_FULL_DESIGN, &design);
				(void)battmgr_get(BATTMGR_BATTERY_GET, BATT_CYCLE_COUNT, &cycles);
			}
			b.percent_hundredths = (int32_t)capacity;
			b.voltage_uv = (int32_t)volt;
			b.current_ua = (int32_t)curr;
			b.temperature_hundredths = (int32_t)temp;
			b.present = present != 0;
			b.external = (usb != 0 || wls != 0);
			b.status = (int32_t)status;
			b.charge_uah = (int32_t)charge;
			b.full_uah = (int32_t)full;
			b.design_uah = (int32_t)design;
			b.cycles = (int32_t)cycles;
			b.usb_type = (int32_t)(usb ? usb_type : wls_type);
			b.usb_voltage_uv = (int32_t)(usb ? usb_volt : wls_volt);
			b.usb_current_ua = (int32_t)(usb ? usb_curr : wls_curr);
			hakios_battery_report(&b);
		} else {
			static uint32_t fastchg_last_vbus;

			soccp_fastchg_parse_args();
			if (round == 0) {
				say("soccp: battmgr: unsupported on this SoCCP firmware (v=%u full=%u); leaving battery reporting to vbat%s\n",
				    st[6], full, fastchg_enabled ? " (mca fastchg active)" : "");
			}
			if (fastchg_enabled == 0) {
				if (round >= 1) {
					break;
				}
			} else {
				soccp_mca_fastchg_step(round, &fastchg_last_vbus);
				delay_for_interval(fastchg_next_poll_ms, NSEC_PER_MSEC);
				continue;
			}
		}
		delay_for_interval(SOCCP_POLL_SECONDS * 1000, NSEC_PER_MSEC);
	}
}

void
hakios_soccp_init(void)
{
	thread_t link_thr, batt_thr;

	if (!PE_parse_boot_argn("soccp", &soccp_mode, sizeof(soccp_mode)) || soccp_mode == 0) {
		return;
	}
	if (!hakios_board_has(HAKIOS_HAS_MODEM_SM8850)) {
		say("soccp: disabled (not an SM8850 board)\n");
		return;
	}
	ipcc_base = ml_io_map(IPCC_PHYS, IPCC_SIZE);
	if (ipcc_base == 0) {
		say("soccp: failed to map IPCC\n");
		return;
	}
	soccp_probe_smem();
	if (!glink_find()) {
		return;
	}
	glink.up = true;
	/* Send GLINK version 1 handshake to SoCCP */
	glink_say(GLINK_VERSION, GLINK_VERSION_1, 0, NULL, 0);
	if (kernel_thread_start(soccp_link_thread, NULL, &link_thr) == KERN_SUCCESS) {
		thread_deallocate(link_thr);
	}
	if (kernel_thread_start(soccp_battmgr_thread, NULL, &batt_thr) == KERN_SUCCESS) {
		thread_deallocate(batt_thr);
	}
}
