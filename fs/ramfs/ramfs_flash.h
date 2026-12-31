/*
 * ramfs on flash (popsicle, 2026-11-23): the memory filesystem kept on a block device. It is how
 * /private/var becomes a real data volume of the phone's storage (the 256 GB DSU file), and in QEMU
 * a virtio disk.
 *
 * What stays the same: the tree (nodes, directory entries, extended attributes, every file's table of
 * slots) lives in memory as before, and every vnode operation works on it as before.
 *
 * What changes: a file's contents are no longer all in memory.
 *   - Every slot has a block of the device beside its page (RAMFS_BLKS(node)[i]; 0 = none).
 *   - A page in memory is always newer than its block: on a flash mount every page is a dirty one.
 *   - A slot with a block and no page reads from the device.
 *
 * A commit (every ramfs_flash_secs seconds when something changed, on sync(2), on unmount, when the
 * dirty pages pass rf_dirty_max, or by sysctl kern.ramfs_flash_commit=1):
 *   1. writes every dirty page to a FRESH block (copy on write) and gives the page back;
 *   2. writes the whole tree, as a stream of records, to fresh blocks chained one to the next;
 *   3. writes a superblock last, into block 0 or 1 by turns (generation & 1).
 * A block that the last commit's tree still names (an overwritten page's old block, the last
 * commit's metadata) is free again only once the next commit is down. A crash at any point leaves
 * the last commit whole, so a mount finds the newest superblock whose stream checks out.
 *
 * (2026-12-15) Deltas. Writing the whole tree every time cost the phone ~600 ms with the mount lock held
 * (446,000 nodes, 92 MB of tree) every 15-20 s, for a handful of changed files: every process that touched
 * /private/var meanwhile waited, and the storage took ~5 MB/s of writes at rest. Now a commit for the timer,
 * sync(2) or dirty pages ("a delta") writes the records of the nodes changed since the last commit only
 * (rm_changed, ramfs_mark in ramfs.c), in a stream whose first record (PREV) names the stream before it;
 * its superblock is version 2. Every other commit (unmount, the run ending, the sysctl), and a delta that
 * would make the chain longer than RF_MAX_DELTAS or its streams more than half the full one, is a full one
 * as before (version 1: what an older kernel reads, so a store left by a clean end still mounts there).
 * Mount reads the chain newest first and takes each node's newest record; what no directory names any
 * longer (deleted since) is dropped by the pass that already drops unnamed nodes. Every stream of the chain
 * stays in use until the next full commit; a delta frees, as before, only the blocks no node names now.
 *
 * Mount: mount(2) data "flash=vblk" (QEMU: `mount ramfs flash=vblk /mnt`), or boot-arg var_flash=vblk
 * for the mount on /private/var. One flash mount at a time.
 *
 * Batched reads can drop the mount lock. A commit drains those readers before writing
 * and keeps the mount lock until it has finished with the old blocks.
 */

#include <kern/thread.h>
#include <sys/sysctl.h>

#define RF_BSIZE        PAGE_SIZE
#define RF_MAGIC        0x31485346494b4148ull   /* "HAKIFSH1" */
#define RF_MMAGIC       0x3141544d494b4148ull   /* "HAKIMTA1" */
#define RF_VERSION      1
#define RF_FIRST        2                       /* blocks 0 and 1: the superblocks */
#define RF_REC_NODE     0x45444f4eu             /* "NODE" */
#define RF_REC_END      0x20444e45u             /* "END " */
#define RF_REC_PREV     0x56455250u             /* "PREV": a delta's first record, the stream before it */
#define RF_VERSION_DELTA 2                      /* a superblock whose stream is a delta */
#define RF_MAX_DELTAS   128                     /* deltas after a full commit, at most */
#define RF_KIND_FULL    1
#define RF_KIND_DELTA   2

/* (RAMFS_BLKS(node), in ramfs.c: the slots' block numbers, after their pages in one allocation) */

int hakios_vblk_rw(uint64_t offset, void *data, size_t len, bool write);
uint64_t hakios_vblk_bytes(void);
int hakios_vblk_flush(void);
int hakios_disk0_publish(uint64_t bytes);
uint64_t hakios_ufs_store_first(void);
uint64_t hakios_ufs_store_bytes(void);
int hakios_ufs_store_rw(uint64_t offset, void *data, size_t len, bool write);

#define RF_DEV_VBLK     0
#define RF_DEV_UFS      1
#define RF_BATCH        64                      /* pages a commit writes in one request, at most (1 MB) */
#define RF_READ_BATCH   64                      /* pages a batched flash read fetches at most (1 MB) */
#define RF_RA_PAGES     16                      /* contiguous pages to read ahead on cache miss (256 KB = 1 UFS slot) */
#define RF_RA_POOL_N    4                       /* preallocated reusable RA scratch slots (4 * 1 MB = 4 MB) */

struct rf_rcache_ent {
	uint64_t blk;                           /* 0 = unused; superblocks (0, 1) are never cached */
	int32_t  hnext;                         /* hash chain next slot index, -1 = end */
	int32_t  lru_prev;                      /* MRU <- prev, -1 = head */
	int32_t  lru_next;                      /* next -> LRU, -1 = tail */
};

struct rf_ent {
	struct ramfs_node *node;
	uint64_t           index;
};

struct rf_super {
	uint64_t magic;
	uint32_t version;
	uint32_t bsize;
	uint64_t gen;
	uint64_t nblocks;
	uint64_t next_ino;
	uint64_t meta_head;
	uint64_t meta_count;
	uint64_t meta_bytes;
	uint64_t meta_sum;
	uint64_t nodes;
	uint64_t time;
	uint64_t sum;                   /* of everything before it */
};

struct rf_mhdr {
	uint64_t magic;
	uint64_t gen;
	uint64_t next;                  /* the next block of the stream, 0 for the last */
	uint32_t len;                   /* payload bytes in this block */
	uint32_t seq;
};
#define RF_MPAY         (RF_BSIZE - sizeof(struct rf_mhdr))

struct rf_node_rec {
	uint32_t magic;
	uint32_t type;
	uint64_t ino;
	uint32_t mode, uid, gid, bsdflags, dpclass, nlink;
	int64_t  t[8];                  /* atime, mtime, ctime, btime: seconds, nanoseconds */
	uint64_t size;
	uint64_t cookies;
	uint32_t nxattr;
	uint32_t pad;
	uint64_t nitems;                /* directory: entries; file: runs of blocks */
};
struct rf_xattr_rec {
	uint32_t namelen;
	uint32_t size;
};
struct rf_dirent_rec {
	uint64_t ino;
	uint64_t cookie;
	uint32_t namelen;
	uint32_t pad;
};
struct rf_run_rec {
	uint64_t index;                 /* the file's slot */
	uint64_t block;                 /* the slot's block; the next slots take the next blocks */
	uint64_t count;
};

/* a stream: where it starts, its blocks, bytes and sum, its node records, the commit that wrote it */
struct rf_desc {
	uint64_t head;
	uint64_t count;
	uint64_t bytes;
	uint64_t sum;
	uint64_t nodes;
	uint64_t gen;
};
struct rf_prev_rec {
	uint32_t       magic;           /* RF_REC_PREV */
	uint32_t       kind;            /* the stream before: RF_KIND_FULL or RF_KIND_DELTA */
	struct rf_desc d;
};

struct ramfs_flash {
	const char *kind;
	int         dev;                /* RF_DEV_* */
	uint8_t    *batch;              /* RF_BATCH pages: neighbouring blocks of a commit go down in one request */
	struct rf_ent *ents;            /* whose pages are in it */
	uint64_t    base;               /* bytes into the device */
	uint64_t    nblocks;
	uint64_t    shown_extra;        /* blocks told as both there and used (the system's part of the phone's file) */
	uint64_t    words;
	uint64_t   *map;                /* blocks in use (the last commit's, and what is written since) */
	uint64_t   *pend;               /* in use until the next commit is down, then free */
	uint64_t   *meta[2];            /* [0]: the streams of the chain (the full one and its deltas); [1]: the one being written */
	struct rf_desc newest;          /* the chain: its newest stream, */
	struct rf_desc full;            /* its full one, */
	uint32_t    ndeltas;            /* how many deltas after it, */
	uint64_t    delta_blocks;       /* and their blocks together */
	uint64_t    used;               /* bits of map */
	uint64_t    cursor;
	uint64_t    gen;                /* the last commit down */
	uint64_t    last_meta;          /* blocks the chain's streams take */
	uint64_t    dirty_max;          /* dirty pages at which a writer commits */
	void       *scratch;            /* a page for reads that are not a whole page, under the mount lock */
	void       *mbuf;               /* the stream's block being written or read */
	uint64_t    errors;
	uint64_t    commits;
	uint32_t    rf_readers;         /* concurrent flash reads holding no rm_lock (under rm_lock) */
	bool        rf_committing;      /* commit waiting/running: blocks new unlocked reads (under rm_lock) */
	bool        stop, stopped;
	int         chan;
	/* Clean block read cache (strictly COW-consistent; invalidated before any block write) */
	lck_mtx_t            rcache_lock;
	bool                 rcache_lock_inited;
	vm_offset_t          rcache_pool;       /* rcache_n * RF_BSIZE contiguous data pages */
	struct rf_rcache_ent *rcache_ents;
	int32_t             *rcache_buckets;
	uint32_t             rcache_n;
	uint32_t             rcache_mask;
	int32_t              rcache_lru_head;
	int32_t              rcache_lru_tail;
	uint64_t             rcache_hits;
	uint64_t             rcache_misses;
	uint64_t             rcache_ra_pages;
	uint64_t             rcache_ra_fail;
	vm_offset_t          rcache_ra_pool;    /* RF_RA_POOL_N * RF_READ_BATCH * RF_BSIZE reusable RA buffers */
	uint32_t             rcache_ra_busy;    /* bitmask of leased RA slots (under rcache_lock) */
};

static LCK_MTX_DECLARE(ramfs_flash_mount_lock, &ramfs_lck_grp);
static struct ramfs_mount *ramfs_flash_mount;  /* the one flash mount */
static TUNABLE(uint32_t, ramfs_flash_secs, "ramfs_flash_secs", 30);
/* ramfs_rcache_mb=N: the clean blocks kept in memory, in MB (default 64, at most 256); 0 = no cache and no read-ahead */
static TUNABLE(uint32_t, ramfs_rcache_mb, "ramfs_rcache_mb", 64);

/* ---- the device & clean block read cache ---- */

static inline uint32_t
rf_rcache_hash(uint64_t blk, uint32_t mask)
{
	return (uint32_t)((blk * 0x9e3779b97f4a7c15ull) >> 32) & mask;
}

static inline void
rf_rcache_lru_remove(struct ramfs_flash *f, int32_t idx)
{
	struct rf_rcache_ent *e = &f->rcache_ents[idx];

	if (e->lru_prev >= 0) {
		f->rcache_ents[e->lru_prev].lru_next = e->lru_next;
	} else {
		f->rcache_lru_head = e->lru_next;
	}
	if (e->lru_next >= 0) {
		f->rcache_ents[e->lru_next].lru_prev = e->lru_prev;
	} else {
		f->rcache_lru_tail = e->lru_prev;
	}
	e->lru_prev = e->lru_next = -1;
}

static inline void
rf_rcache_lru_push_head(struct ramfs_flash *f, int32_t idx)
{
	struct rf_rcache_ent *e = &f->rcache_ents[idx];

	e->lru_prev = -1;
	e->lru_next = f->rcache_lru_head;
	if (f->rcache_lru_head >= 0) {
		f->rcache_ents[f->rcache_lru_head].lru_prev = idx;
	} else {
		f->rcache_lru_tail = idx;
	}
	f->rcache_lru_head = idx;
}

static inline void
rf_rcache_lru_push_tail(struct ramfs_flash *f, int32_t idx)
{
	struct rf_rcache_ent *e = &f->rcache_ents[idx];

	e->lru_next = -1;
	e->lru_prev = f->rcache_lru_tail;
	if (f->rcache_lru_tail >= 0) {
		f->rcache_ents[f->rcache_lru_tail].lru_next = idx;
	} else {
		f->rcache_lru_head = idx;
	}
	f->rcache_lru_tail = idx;
}

static inline void
rf_rcache_hash_remove(struct ramfs_flash *f, int32_t idx)
{
	uint64_t blk = f->rcache_ents[idx].blk;
	uint32_t h;
	int32_t *pp;

	if (blk == 0) {
		return;
	}
	h = rf_rcache_hash(blk, f->rcache_mask);
	pp = &f->rcache_buckets[h];
	while (*pp >= 0) {
		if (*pp == idx) {
			*pp = f->rcache_ents[idx].hnext;
			f->rcache_ents[idx].hnext = -1;
			f->rcache_ents[idx].blk = 0;
			return;
		}
		pp = &f->rcache_ents[*pp].hnext;
	}
}

static inline int32_t
rf_rcache_find_locked(struct ramfs_flash *f, uint64_t blk)
{
	int32_t idx = f->rcache_buckets[rf_rcache_hash(blk, f->rcache_mask)];

	while (idx >= 0) {
		if (f->rcache_ents[idx].blk == blk) {
			return idx;
		}
		idx = f->rcache_ents[idx].hnext;
	}
	return -1;
}

static inline void
rf_rcache_put_locked(struct ramfs_flash *f, uint64_t blk, const void *src)
{
	int32_t idx;
	uint32_t h;

	if (blk < RF_FIRST || f->rcache_n == 0) {
		return;
	}
	idx = rf_rcache_find_locked(f, blk);
	if (idx >= 0) {
		memcpy((void *)(f->rcache_pool + (vm_offset_t)idx * RF_BSIZE), src, RF_BSIZE);
		if (idx != f->rcache_lru_head) {
			rf_rcache_lru_remove(f, idx);
			rf_rcache_lru_push_head(f, idx);
		}
		return;
	}
	idx = f->rcache_lru_tail;
	if (idx < 0) {
		return;
	}
	rf_rcache_lru_remove(f, idx);
	if (f->rcache_ents[idx].blk != 0) {
		rf_rcache_hash_remove(f, idx);
	}
	f->rcache_ents[idx].blk = blk;
	h = rf_rcache_hash(blk, f->rcache_mask);
	f->rcache_ents[idx].hnext = f->rcache_buckets[h];
	f->rcache_buckets[h] = idx;
	memcpy((void *)(f->rcache_pool + (vm_offset_t)idx * RF_BSIZE), src, RF_BSIZE);
	rf_rcache_lru_push_head(f, idx);
}

static void
rf_rcache_inval(struct ramfs_flash *f, uint64_t blk, uint64_t n)
{
	if (f->rcache_n == 0 || n == 0) {
		return;
	}
	lck_mtx_lock(&f->rcache_lock);
	for (uint64_t k = 0; k < n; k++) {
		uint64_t b = blk + k;
		int32_t idx;

		if (b < RF_FIRST) {
			continue;
		}
		idx = rf_rcache_find_locked(f, b);
		if (idx >= 0) {
			rf_rcache_hash_remove(f, idx);
			rf_rcache_lru_remove(f, idx);
			rf_rcache_lru_push_tail(f, idx);
		}
	}
	lck_mtx_unlock(&f->rcache_lock);
}

/*
 * Both pools are optional. Charge them to the shared half used by file pages
 * and leave the private data range to allocations such as code signatures.
 */
static kern_return_t
rf_pool_alloc(vm_offset_t *addr, uint32_t pages)
{
	kern_return_t kr = KERN_NO_SPACE;

	if (os_atomic_add(&ramfs_shared_pages, pages, relaxed) <= ramfs_shared_cap(2)) {
		kr = kmem_alloc(kernel_map, addr, (vm_size_t)pages * RF_BSIZE,
		    KMA_KOBJECT | KMA_DATA_SHARED, VM_KERN_MEMORY_FILE);
	}
	if (kr != KERN_SUCCESS) {
		os_atomic_sub(&ramfs_shared_pages, pages, relaxed);
	}
	return kr;
}

static void
rf_pool_free(vm_offset_t addr, uint32_t pages)
{
	kmem_free(kernel_map, addr, (vm_size_t)pages * RF_BSIZE);
	os_atomic_sub(&ramfs_shared_pages, pages, relaxed);
}

static void
rf_rcache_init(struct ramfs_flash *f)
{
	uint32_t mb = ramfs_rcache_mb;
	uint32_t nslots, nbuckets;
	vm_offset_t pool = 0;
	kern_return_t kr;

	if (mb == 0) {
		return;
	}
	if (mb > 256u) {
		mb = 256u;
	}
	nslots = (mb << 20) / RF_BSIZE;
	if (nslots < 64u) {
		return;
	}
	nbuckets = 1u;
	while (nbuckets < nslots * 2u) {
		nbuckets <<= 1;
	}
	kr = rf_pool_alloc(&pool, nslots);
	if (kr != KERN_SUCCESS) {
		printf("ramfs-flash: read cache (%u MB) skipped: no room in shared data (%d)\n", mb, kr);
		return;
	}
	f->rcache_ents = kalloc_data((size_t)nslots * sizeof(struct rf_rcache_ent), Z_WAITOK | Z_ZERO);
	f->rcache_buckets = kalloc_data((size_t)nbuckets * sizeof(int32_t), Z_WAITOK);
	if (f->rcache_ents == NULL || f->rcache_buckets == NULL) {
		if (f->rcache_ents != NULL) {
			kfree_data(f->rcache_ents, (size_t)nslots * sizeof(struct rf_rcache_ent));
			f->rcache_ents = NULL;
		}
		if (f->rcache_buckets != NULL) {
			kfree_data(f->rcache_buckets, (size_t)nbuckets * sizeof(int32_t));
			f->rcache_buckets = NULL;
		}
		rf_pool_free(pool, nslots);
		printf("ramfs-flash: read cache (%u MB) metadata alloc failed\n", mb);
		return;
	}
	for (uint32_t i = 0; i < nbuckets; i++) {
		f->rcache_buckets[i] = -1;
	}
	for (uint32_t i = 0; i < nslots; i++) {
		f->rcache_ents[i].blk = 0;
		f->rcache_ents[i].hnext = -1;
		f->rcache_ents[i].lru_prev = (int32_t)i - 1;
		f->rcache_ents[i].lru_next = (i + 1u < nslots) ? (int32_t)(i + 1u) : -1;
	}
	lck_mtx_init(&f->rcache_lock, &ramfs_lck_grp, LCK_ATTR_NULL);
	f->rcache_lock_inited = true;
	f->rcache_pool = pool;
	f->rcache_n = nslots;
	f->rcache_mask = nbuckets - 1u;
	f->rcache_lru_head = 0;
	f->rcache_lru_tail = (int32_t)(nslots - 1u);
	{
		vm_offset_t ra_pool = 0;
		uint32_t ra_pages = RF_RA_POOL_N * RF_READ_BATCH;
		kern_return_t rkr = rf_pool_alloc(&ra_pool, ra_pages);

		if (rkr == KERN_SUCCESS) {
			f->rcache_ra_pool = ra_pool;
			f->rcache_ra_busy = 0;
		} else {
			printf("ramfs-flash: read-ahead pool (%u MB) skipped: no room in shared data (%d)\n",
			    (uint32_t)((ra_pages * RF_BSIZE) >> 20), rkr);
		}
	}
	printf("ramfs-flash: clean block read cache enabled: %u MB (%u pages of %u KB, %u buckets, ra=%u, ra_slots=%u)\n",
	    mb, nslots, RF_BSIZE / 1024, nbuckets, RF_RA_PAGES, f->rcache_ra_pool != 0 ? RF_RA_POOL_N : 0u);
}

static int
rf_io_raw(struct ramfs_flash *f, uint64_t blk, void *buf, uint64_t n, bool write)
{
	int error;

	if (blk >= f->nblocks || n > f->nblocks - blk) {
		return EINVAL;
	}
	if (f->dev == RF_DEV_UFS) {
		error = hakios_ufs_store_rw(f->base + blk * RF_BSIZE, buf, (size_t)(n * RF_BSIZE), write);
	} else {
		error = hakios_vblk_rw(f->base + blk * RF_BSIZE, buf, (size_t)(n * RF_BSIZE), write);
	}
	if (error) {
		uint64_t err_n = __atomic_fetch_add(&f->errors, 1, __ATOMIC_RELAXED) + 1;

		if ((err_n & (err_n - 1)) == 0) {
			printf("ramfs-flash: %s of block %llu failed: %d (%llu errors)\n", write ? "write" : "read", blk,
			    error, err_n);
		}
	}
	return error;
}

/*
 * Cached read of `want` contiguous blocks starting at `blk` into `buf`.
 * When `populate_cache` is true, cache misses populate rcache and may read ahead up to
 * RF_RA_PAGES beyond `chunk` (capped at RF_READ_BATCH). When false (e.g. executable
 * pagein), cache hits are served from rcache but misses bypass cache insertion and RA so
 * large one-shot code streams do not thrash hot data pages.
 * Never holds rcache_lock across device I/O.
 */
static int
rf_read_cached_ra(struct ramfs_flash *f, uint64_t blk, void *buf, uint64_t want, uint64_t ra_total,
    bool populate_cache)
{
	uint8_t *dst = (uint8_t *)buf;

	if (want == 0) {
		return 0;
	}
	if (blk >= f->nblocks || want > f->nblocks - blk) {
		return EINVAL;
	}
	if (!populate_cache || ra_total < want) {
		ra_total = want;
	}
	if (ra_total > f->nblocks - blk) {
		ra_total = f->nblocks - blk;
	}
	if (f->rcache_n == 0 || blk < RF_FIRST) {
		return rf_io_raw(f, blk, buf, want, false);
	}

	while (want > 0) {
		uint64_t chunk = want > 64u ? 64u : want;
		uint64_t hit_mask = 0;
		uint64_t first_miss = chunk, misses = 0;

		lck_mtx_lock(&f->rcache_lock);
		for (uint64_t k = 0; k < chunk; k++) {
			int32_t idx = rf_rcache_find_locked(f, blk + k);

			if (idx >= 0) {
				memcpy(dst + (size_t)(k * RF_BSIZE),
				    (const void *)(f->rcache_pool + (vm_offset_t)idx * RF_BSIZE), RF_BSIZE);
				if (idx != f->rcache_lru_head) {
					rf_rcache_lru_remove(f, idx);
					rf_rcache_lru_push_head(f, idx);
				}
				hit_mask |= (1ull << k);
				f->rcache_hits++;
			} else {
				if (first_miss == chunk) {
					first_miss = k;
				}
				misses++;
				f->rcache_misses++;
			}
		}
		lck_mtx_unlock(&f->rcache_lock);

		if (misses > 0) {
			/* On populating reads with contiguous blocks ahead, append up to RF_RA_PAGES (capped at RF_READ_BATCH) */
			uint64_t ra_limit = MIN((uint64_t)RF_READ_BATCH, chunk + (uint64_t)RF_RA_PAGES);
			uint64_t ra_end = MIN(ra_total, ra_limit);
			bool did_ra = false;

			if (populate_cache && want <= chunk && ra_end > chunk && first_miss < chunk) {
				uint64_t fetch_n = ra_end - first_miss;
				int ra_slot = -1;
				uint8_t *tmp = NULL;

				if (f->rcache_ra_pool != 0 && fetch_n <= RF_READ_BATCH) {
					lck_mtx_lock(&f->rcache_lock);
					for (int s = 0; s < RF_RA_POOL_N; s++) {
						if ((f->rcache_ra_busy & (1u << s)) == 0) {
							f->rcache_ra_busy |= (1u << s);
							ra_slot = s;
							break;
						}
					}
					lck_mtx_unlock(&f->rcache_lock);
					if (ra_slot >= 0) {
						tmp = (uint8_t *)(f->rcache_ra_pool +
						    (vm_offset_t)ra_slot * RF_READ_BATCH * RF_BSIZE);
					}
				}
				if (tmp != NULL) {
					int err = rf_io_raw(f, blk + first_miss, tmp, fetch_n, false);

					if (err != 0) {
						lck_mtx_lock(&f->rcache_lock);
						f->rcache_ra_busy &= ~(1u << ra_slot);
						lck_mtx_unlock(&f->rcache_lock);
						return err;
					}
					for (uint64_t k = first_miss; k < chunk; k++) {
						if ((hit_mask & (1ull << k)) == 0) {
							memcpy(dst + (size_t)(k * RF_BSIZE),
							    tmp + (size_t)((k - first_miss) * RF_BSIZE), RF_BSIZE);
						}
					}
					lck_mtx_lock(&f->rcache_lock);
					for (uint64_t k = 0; k < fetch_n; k++) {
						rf_rcache_put_locked(f, blk + first_miss + k,
						    tmp + (size_t)(k * RF_BSIZE));
					}
					f->rcache_ra_pages += (ra_end - chunk);
					f->rcache_ra_busy &= ~(1u << ra_slot);
					lck_mtx_unlock(&f->rcache_lock);
					did_ra = true;
				} else {
					__atomic_fetch_add(&f->rcache_ra_fail, 1, __ATOMIC_RELAXED);
				}
			}
			if (!did_ra) {
				uint64_t k = first_miss;

				while (k < chunk) {
					if ((hit_mask & (1ull << k)) != 0) {
						k++;
						continue;
					}
					uint64_t ms = k;

					while (k < chunk && (hit_mask & (1ull << k)) == 0) {
						k++;
					}
					uint64_t mn = k - ms;
					int err = rf_io_raw(f, blk + ms, dst + (size_t)(ms * RF_BSIZE), mn, false);

					if (err != 0) {
						return err;
					}
					if (populate_cache) {
						lck_mtx_lock(&f->rcache_lock);
						for (uint64_t j = 0; j < mn; j++) {
							rf_rcache_put_locked(f, blk + ms + j,
							    dst + (size_t)((ms + j) * RF_BSIZE));
						}
						lck_mtx_unlock(&f->rcache_lock);
					}
				}
			}
		}

		blk += chunk;
		dst += (size_t)(chunk * RF_BSIZE);
		want -= chunk;
		ra_total = ra_total > chunk ? ra_total - chunk : 0;
	}
	return 0;
}

static int
rf_io_n(struct ramfs_flash *f, uint64_t blk, void *buf, uint64_t n, bool write)
{
	if (write) {
		rf_rcache_inval(f, blk, n);
		return rf_io_raw(f, blk, buf, n, true);
	}
	return rf_read_cached_ra(f, blk, buf, n, n, true);
}

static int
rf_read_nocache(struct ramfs_flash *f, uint64_t blk, void *buf, uint64_t n)
{
	return rf_read_cached_ra(f, blk, buf, n, n, false);
}

static int
rf_io(struct ramfs_flash *f, uint64_t blk, void *buf, bool write)
{
	return rf_io_n(f, blk, buf, 1, write);
}

static int
rf_flush(struct ramfs_flash *f)
{
	if (f->dev == RF_DEV_UFS) {
		return 0;               /* (the loader flushes every write and reads it back before it answers) */
	}
	return hakios_vblk_flush();     /* (virtio: the device's write cache down to its file) */
}

static uint64_t
rf_sum(uint64_t h, const void *p, size_t n)
{
	const uint8_t *b = p;

	for (size_t i = 0; i < n; i++) {
		h = (h ^ b[i]) * 0x100000001b3ull;
	}
	return h;
}
#define RF_SUM0         0xcbf29ce484222325ull

/* ---- blocks ---- */

static inline bool
rf_test(const uint64_t *m, uint64_t b)
{
	return (m[b / 64] >> (b % 64)) & 1;
}
static inline void
rf_set(uint64_t *m, uint64_t b)
{
	m[b / 64] |= 1ull << (b % 64);
}
static inline void
rf_clr(uint64_t *m, uint64_t b)
{
	m[b / 64] &= ~(1ull << (b % 64));
}

/* a free block, taken; 0 when there is none. `meta`: part of this commit's stream. The mount lock is held. */
static uint64_t
rf_alloc(struct ramfs_flash *f, bool meta)
{
	uint64_t start = f->cursor < RF_FIRST || f->cursor >= f->nblocks ? RF_FIRST : f->cursor;

	for (int pass = 0; pass < 2; pass++) {
		uint64_t from = pass == 0 ? start : RF_FIRST, to = pass == 0 ? f->nblocks : start;

		for (uint64_t w = from / 64; w * 64 < to; w++) {
			uint64_t bits = ~f->map[w];

			if (w == from / 64) {
				bits &= ~0ull << (from % 64);
			}
			while (bits != 0) {
				uint64_t b = w * 64 + (uint64_t)__builtin_ctzll(bits);

				if (b >= to) {
					break;
				}
				rf_set(f->map, b);
				if (meta) {
					rf_set(f->meta[1], b);
				}
				f->used++;
				f->cursor = b + 1;
				return b;
			}
		}
	}
	return 0;
}

/* a block no longer named by the tree in memory: free after the next commit. The mount lock is held. */
static void
rf_unref(struct ramfs_flash *f, uint64_t b)
{
	if (b >= RF_FIRST && b < f->nblocks) {
		rf_set(f->pend, b);
	}
}

/* room for `pages` more dirty pages, each of which a commit gives a fresh block. The mount lock is held. */
static bool
ramfs_flash_room(struct ramfs_mount *rm, uint64_t pages)
{
	struct ramfs_flash *f = rm->rm_flash;
	uint64_t reserve = 2 * f->last_meta + 64;

	return f->used + rm->rm_fdirty + pages + reserve <= f->nblocks;
}

static void
rf_recount(struct ramfs_flash *f)
{
	uint64_t n = 0;

	for (uint64_t w = 0; w < f->words; w++) {
		n += (uint64_t)__builtin_popcountll(f->map[w]);
	}
	f->used = n;
}

/* ---- the slots' tables, with their blocks after their pages on a flash mount ---- */

static inline uint64_t
ramfs_slot_size(struct ramfs_mount *rm)
{
	return rm->rm_flash != NULL ? 2 * sizeof(void *) : sizeof(void *);
}

static void **
ramfs_slots_new(struct ramfs_mount *rm, uint64_t n, zalloc_flags_t flags)
{
	return kalloc_type(void *, n * (rm->rm_flash != NULL ? 2 : 1), flags | Z_ZERO);
}

static void
ramfs_slots_del(struct ramfs_mount *rm, void **slots, uint64_t n)
{
	kfree_type(void *, n * (rm->rm_flash != NULL ? 2 : 1), slots);
}

/* the first `count` slots of the node's table (pages and blocks) into `to`, a table of `ton` slots */
static void
ramfs_slots_copy(struct ramfs_mount *rm, void **to, uint64_t ton, struct ramfs_node *node, uint64_t count)
{
	memcpy(to, node->rn_pages, count * sizeof(void *));
	if (rm->rm_flash != NULL) {
		memcpy(to + ton, RAMFS_BLKS(node), count * sizeof(uint64_t));
	}
}

/* ---- contents ---- */

/* a slot with a block and no page, read: `len` bytes from `off` of its page into dst. The mount lock is held. */
static void
ramfs_flash_fetch(struct ramfs_mount *rm, uint64_t blk, uint64_t off, void *dst, size_t len)
{
	struct ramfs_flash *f = rm->rm_flash;

	if (((uintptr_t)dst & PAGE_MASK) == 0 && (off & PAGE_MASK) == 0 && len == PAGE_SIZE) {
		if (rf_io(f, blk, dst, false) != 0) {
			bzero(dst, len);
		}
		return;
	}
	if (rf_io(f, blk, f->scratch, false) != 0) {
		bzero(dst, len);
		return;
	}
	memcpy(dst, (char *)f->scratch + (off & PAGE_MASK), len);
}

/*
 * A file cut inside a page that is only on the device: the rest of that page zeroed, into a fresh block at once
 * (copy on write, like everything else). The mount lock is held.
 */
static void
ramfs_flash_cut(struct ramfs_mount *rm, struct ramfs_node *node, uint64_t index, size_t keep)
{
	struct ramfs_flash *f = rm->rm_flash;
	uint64_t *blks = RAMFS_BLKS(node), nb;

	if (rf_io(f, blks[index], f->scratch, false) != 0) {
		return;
	}
	bzero((char *)f->scratch + keep, PAGE_SIZE - keep);
	nb = rf_alloc(f, false);
	if (nb == 0 || rf_io(f, nb, f->scratch, true) != 0) {
		printf("ramfs-flash: inode %llu: the cut page could not be written (block %llu)\n", node->rn_ino, nb);
		if (nb != 0) {
			rf_unref(f, nb);
		}
		return;
	}
	rf_unref(f, blks[index]);
	blks[index] = nb;
}

/* ---- the stream ---- */

struct rf_stream {
	struct ramfs_flash *f;
	struct rf_mhdr     *hdr;        /* the block being filled (in f->batch) or read (f->mbuf) */
	uint64_t            blk;        /* the block being filled or read */
	uint64_t            bfirst;     /* writing: the first block of the batch, and how many it has */
	uint32_t            bn;
	uint64_t            head;
	uint64_t            count;
	uint64_t            bytes;
	uint64_t            sum;
	uint32_t            pos;        /* in the payload */
	int                 error;
};

static void
rf_w_begin(struct rf_stream *s, struct ramfs_flash *f)
{
	bzero(s, sizeof(*s));
	s->f = f;
	s->sum = RF_SUM0;
	s->blk = s->head = s->bfirst = rf_alloc(f, true);
	s->bn = 1;
	s->count = 1;
	s->hdr = (struct rf_mhdr *)f->batch;
	if (s->blk == 0) {
		s->error = ENOSPC;
	}
	bzero(f->batch, RF_BSIZE);
}

/* the block being filled is done, `next` the one after it (0: the last): down with the batch unless `next` joins it */
static void
rf_w_block(struct rf_stream *s, uint64_t next)
{
	struct rf_mhdr *h = s->hdr;
	struct ramfs_flash *f = s->f;

	h->magic = RF_MMAGIC;
	h->gen = f->gen + 1;
	h->next = next;
	h->len = s->pos;
	h->seq = (uint32_t)(s->count - 1);
	if (next != 0 && next == s->blk + 1 && s->bn < RF_BATCH) {
		s->bn++;
	} else {
		if (s->error == 0) {
			s->error = rf_io_n(f, s->bfirst, f->batch, s->bn, true);
		}
		s->bfirst = next;
		s->bn = 1;
	}
	s->hdr = (struct rf_mhdr *)(f->batch + (size_t)(s->bn - 1) * RF_BSIZE);
	bzero(s->hdr, RF_BSIZE);
}

static void
rf_put(struct rf_stream *s, const void *src, size_t n)
{
	const uint8_t *p = src;

	s->sum = rf_sum(s->sum, src, n);
	s->bytes += n;
	while (n > 0 && s->error == 0) {
		size_t room = RF_MPAY - s->pos, k;

		if (room == 0) {
			uint64_t next = rf_alloc(s->f, true);

			if (next == 0) {
				s->error = ENOSPC;
				return;
			}
			rf_w_block(s, next);
			s->blk = next;
			s->count++;
			s->pos = 0;
			continue;
		}
		k = MIN(room, n);
		memcpy((uint8_t *)s->hdr + sizeof(struct rf_mhdr) + s->pos, p, k);
		s->pos += (uint32_t)k;
		p += k;
		n -= k;
	}
}

static int
rf_get(struct rf_stream *s, void *dst, size_t n, const struct rf_desc *sb)
{
	uint8_t *p = dst;

	while (n > 0) {
		size_t k;

		if (s->error) {
			return s->error;
		}
		if (s->pos == s->hdr->len) {
			uint64_t next = s->hdr->next;

			if (next == 0 || s->count >= sb->count) {
				return s->error = EIO;
			}
			s->blk = next;
			if ((s->error = rf_io(s->f, next, s->f->mbuf, false)) != 0) {
				return s->error;
			}
			s->count++;
			if (s->hdr->magic != RF_MMAGIC || s->hdr->gen != sb->gen || s->hdr->seq != s->count - 1 ||
			    s->hdr->len > RF_MPAY) {
				return s->error = EIO;
			}
			s->pos = 0;
			continue;
		}
		k = MIN((size_t)(s->hdr->len - s->pos), n);
		memcpy(p, (uint8_t *)s->hdr + sizeof(struct rf_mhdr) + s->pos, k);
		s->pos += (uint32_t)k;
		p += k;
		n -= k;
	}
	s->sum = rf_sum(s->sum, dst, (size_t)(p - (uint8_t *)dst));
	s->bytes += (uint64_t)(p - (uint8_t *)dst);
	return 0;
}

/* n bytes of the stream read and not kept (a record an older stream has, which a newer one replaced) */
static int
rf_skip(struct rf_stream *s, uint64_t n, const struct rf_desc *d)
{
	uint8_t tmp[256];
	int error = 0;

	while (n > 0 && error == 0) {
		size_t k = (size_t)MIN(n, (uint64_t)sizeof(tmp));

		error = rf_get(s, tmp, k, d);
		n -= k;
	}
	return error;
}

/* ---- commit ---- */

static void
rf_put_node(struct rf_stream *s, struct ramfs_node *node)
{
	struct rf_node_rec r;
	struct ramfs_xattr *xa;
	struct ramfs_dirent *de;

	bzero(&r, sizeof(r));
	r.magic = RF_REC_NODE;
	r.type = (uint32_t)node->rn_type;
	r.ino = node->rn_ino;
	r.mode = node->rn_mode;
	r.uid = node->rn_uid;
	r.gid = node->rn_gid;
	r.bsdflags = node->rn_bsdflags;
	r.dpclass = node->rn_dpclass;
	r.nlink = node->rn_nlink;
	r.t[0] = node->rn_atime.tv_sec; r.t[1] = node->rn_atime.tv_nsec;
	r.t[2] = node->rn_mtime.tv_sec; r.t[3] = node->rn_mtime.tv_nsec;
	r.t[4] = node->rn_ctime.tv_sec; r.t[5] = node->rn_ctime.tv_nsec;
	r.t[6] = node->rn_btime.tv_sec; r.t[7] = node->rn_btime.tv_nsec;
	r.size = node->rn_size;
	r.cookies = node->rn_cookies;
	TAILQ_FOREACH(xa, &node->rn_xattrs, rx_link) {
		r.nxattr++;
	}
	if (node->rn_type == VDIR) {
		r.nitems = node->rn_nentries;
	} else if (node->rn_type == VREG && node->rn_nslots != 0) {
		uint64_t *b = RAMFS_BLKS(node);

		for (uint64_t i = 0; i < node->rn_nslots; i++) {
			if (b[i] != 0 && (i == 0 || b[i - 1] == 0 || b[i] != b[i - 1] + 1)) {
				r.nitems++;
			}
		}
	}
	rf_put(s, &r, sizeof(r));
	if (node->rn_type == VLNK) {
		rf_put(s, node->rn_target, (size_t)node->rn_size);
	}
	TAILQ_FOREACH(xa, &node->rn_xattrs, rx_link) {
		struct rf_xattr_rec x = { .namelen = (uint32_t)xa->rx_namelen, .size = (uint32_t)xa->rx_size };

		rf_put(s, &x, sizeof(x));
		rf_put(s, xa->rx_name, xa->rx_namelen);
		if (xa->rx_size != 0) {
			rf_put(s, xa->rx_data, xa->rx_size);
		}
	}
	if (node->rn_type == VDIR) {
		TAILQ_FOREACH(de, &node->rn_entries, rd_link) {
			struct rf_dirent_rec d = { .ino = de->rd_node->rn_ino, .cookie = de->rd_cookie, .namelen = de->rd_namelen };

			rf_put(s, &d, sizeof(d));
			rf_put(s, de->rd_name, de->rd_namelen);
		}
	} else if (node->rn_type == VREG && node->rn_nslots != 0) {
		uint64_t *b = RAMFS_BLKS(node);

		for (uint64_t i = 0; i < node->rn_nslots;) {
			struct rf_run_rec run;

			if (b[i] == 0) {
				i++;
				continue;
			}
			run.index = i;
			run.block = b[i];
			run.count = 1;
			while (i + run.count < node->rn_nslots && b[i + run.count] == run.block + run.count) {
				run.count++;
			}
			rf_put(s, &run, sizeof(run));
			i += run.count;
		}
	}
}

/*
 * The batch down: `n` pages for blocks first.. (taken already). Written: every page's slot names its new block, the old one
 * is free after this commit, the page given back. Not: the blocks free again, the pages stay dirty.
 */
static int
rf_batch_down(struct ramfs_mount *rm, uint64_t first, uint32_t n, uint64_t *pages, uint64_t *io_abs)
{
	struct ramfs_flash *f = rm->rm_flash;
	uint64_t a = mach_absolute_time();
	int error;

	if (n == 0) {
		return 0;
	}
	error = rf_io_n(f, first, f->batch, n, true);
	*io_abs += mach_absolute_time() - a;
	if (error) {
		for (uint32_t k = 0; k < n; k++) {
			rf_clr(f->map, first + k);
		}
		f->used -= n;
		return error;
	}
	for (uint32_t k = 0; k < n; k++) {
		struct ramfs_node *node = f->ents[k].node;
		uint64_t i = f->ents[k].index, *b = RAMFS_BLKS(node);

		if (b[i] != 0) {
			rf_unref(f, b[i]);
		}
		b[i] = first + k;
		ramfs_mark(node);               /* (its record names the new block) */
		ramfs_page_free(node->rn_pages[i]);
		node->rn_pages[i] = NULL;
		node->rn_nalloc--;
		rm->rm_pages--;
		rm->rm_fdirty--;
		os_atomic_dec(&ramfs_pages_in_use, relaxed);
		(*pages)++;
	}
	return 0;
}

/* whether a commit is a full one (every node) rather than a delta (the changed ones): see the top of this file */
static bool
rf_full_wanted(struct ramfs_flash *f, const char *why)
{
	return f->newest.gen == 0 || f->ndeltas >= RF_MAX_DELTAS || f->delta_blocks > f->full.count / 2 ||
	    (strcmp(why, "timer") != 0 && strcmp(why, "sync") != 0 && strcmp(why, "dirty pages") != 0);
}

/* the nodes a commit goes through: every one (`all`, by the hash's chains from *h), or the changed ones */
static struct ramfs_node *
rf_next_node(struct ramfs_mount *rm, bool all, struct ramfs_node *node, uint32_t *h)
{
	if (!all) {
		return node == NULL ? TAILQ_FIRST(&rm->rm_changed) : TAILQ_NEXT(node, rn_clink);
	}
	node = node == NULL ? NULL : node->rn_hnext;
	while (node == NULL && *h < RAMFS_HASH_SIZE) {
		node = rm->rm_hash[(*h)++];
	}
	return node;
}

/* Everything changed since the last commit, down. The mount lock is held (and kept throughout). */
static int
ramfs_flash_commit_locked(struct ramfs_mount *rm, const char *why)
{
	struct ramfs_flash *f = rm->rm_flash;
	struct ramfs_node *node;
	struct rf_stream s;
	struct rf_super *sb;
	struct rf_desc d;
	uint64_t t0 = mach_absolute_time(), t1, pages = 0, nodes = 0, ns, io_abs = 0, io_ns;
	uint32_t end = RF_REC_END, h;
	bool full;
	int error = 0;

	if (f == NULL) {
		return 0;
	}
	while (f->rf_committing) {
		(void)msleep(&f->rf_committing, &rm->rm_lock, PRIBIO, "ramfs-fc-wait", NULL);
	}
	if (!rm->rm_dirty && rm->rm_fdirty == 0) {
		return 0;
	}
	f->rf_committing = true;
	while (f->rf_readers > 0) {
		(void)msleep(&f->rf_readers, &rm->rm_lock, PRIBIO, "ramfs-fc-rdr", NULL);
	}
	full = rf_full_wanted(f, why);

	/*
	 * 1. the dirty pages, to fresh blocks: runs of neighbouring blocks a request each. A delta looks at the changed
	 * nodes only: a node with a page in memory is one (ramfs_store marks it, and a commit's pages are all given back).
	 */
	{
		uint64_t first = 0;
		uint32_t n = 0;

		h = 0;
		for (node = rf_next_node(rm, full, NULL, &h); node != NULL && !error; node = rf_next_node(rm, full, node, &h)) {
			if (node->rn_type != VREG || node->rn_nalloc == 0) {
				continue;
			}
			for (uint64_t i = 0; i < node->rn_nslots && !error; i++) {
				uint64_t nb;

				if (node->rn_pages[i] == NULL) {
					continue;
				}
				nb = rf_alloc(f, false);
				if (nb == 0) {
					error = ENOSPC;
					break;
				}
				if (n != 0 && (nb != first + n || n == RF_BATCH)) {
					error = rf_batch_down(rm, first, n, &pages, &io_abs);
					n = 0;
					if (error) {
						rf_clr(f->map, nb);
						f->used--;
						break;
					}
				}
				if (n == 0) {
					first = nb;
				}
				memcpy(f->batch + (size_t)n * RF_BSIZE, node->rn_pages[i], RF_BSIZE);
				f->ents[n].node = node;
				f->ents[n].index = i;
				n++;
			}
		}
		if (!error) {
			error = rf_batch_down(rm, first, n, &pages, &io_abs);
		} else if (n != 0) {
			for (uint32_t k = 0; k < n; k++) {      /* (taken, never written) */
				rf_clr(f->map, first + k);
			}
			f->used -= n;
		}
	}

	/* 2. the tree: every node still named somewhere (full), or the changed ones after the chain's newest stream */
	if (!error) {
		rf_w_begin(&s, f);
		if (!full) {
			struct rf_prev_rec prev;

			bzero(&prev, sizeof(prev));
			prev.magic = RF_REC_PREV;
			prev.kind = f->ndeltas == 0 ? RF_KIND_FULL : RF_KIND_DELTA;
			prev.d = f->newest;
			rf_put(&s, &prev, sizeof(prev));
		}
		h = 0;
		for (node = rf_next_node(rm, full, NULL, &h); node != NULL; node = rf_next_node(rm, full, node, &h)) {
			if (node->rn_nlink == 0 && node != rm->rm_root) {
				continue;
			}
			rf_put_node(&s, node);
			nodes++;
		}
		rf_put(&s, &end, sizeof(end));
		rf_w_block(&s, 0);
		error = s.error;
	}
	if (!error) {
		error = rf_flush(f);
	}

	/* 3. the superblock, last */
	if (!error) {
		sb = f->scratch;
		bzero(sb, RF_BSIZE);
		sb->magic = RF_MAGIC;
		sb->version = full ? RF_VERSION : RF_VERSION_DELTA;
		sb->bsize = RF_BSIZE;
		sb->gen = f->gen + 1;
		sb->nblocks = f->nblocks;
		sb->next_ino = rm->rm_next_ino;
		sb->meta_head = s.head;
		sb->meta_count = s.count;
		sb->meta_bytes = s.bytes;
		sb->meta_sum = s.sum;
		sb->nodes = nodes;
		{
			struct timespec now;

			nanotime(&now);
			sb->time = (uint64_t)now.tv_sec;
		}
		sb->sum = rf_sum(RF_SUM0, sb, offsetof(struct rf_super, sum));
		error = rf_io(f, sb->gen & 1, sb, true);
		if (!error) {
			error = rf_flush(f);
		}
	}

	if (error) {
		/* this commit's stream is no one's: its blocks free again; the last commit stands (its changed nodes stay listed) */
		for (uint64_t w = 0; w < f->words; w++) {
			f->map[w] &= ~f->meta[1][w];
			f->meta[1][w] = 0;
		}
		rf_recount(f);
		printf("ramfs-flash: commit (%s) FAILED: %d -- generation %llu stands\n", why, error, f->gen);
		f->rf_committing = false;
		wakeup(&f->rf_committing);
		return error;
	}

	/*
	 * down: what no node names now is free (pend); after a full commit, the old chain's streams too. A delta's
	 * stream joins the chain's.
	 */
	for (uint64_t w = 0; w < f->words; w++) {
		f->map[w] &= ~(f->pend[w] | (full ? f->meta[0][w] : 0));
		f->meta[0][w] = full ? f->meta[1][w] : (f->meta[0][w] | f->meta[1][w]);
		f->meta[1][w] = 0;
		f->pend[w] = 0;
	}
	rf_recount(f);
	d.head = s.head;
	d.count = s.count;
	d.bytes = s.bytes;
	d.sum = s.sum;
	d.nodes = nodes;
	d.gen = f->gen + 1;
	f->gen++;
	f->newest = d;
	if (full) {
		f->full = d;
		f->ndeltas = 0;
		f->delta_blocks = 0;
	} else {
		f->ndeltas++;
		f->delta_blocks += s.count;
	}
	f->last_meta = f->full.count + f->delta_blocks;
	f->commits++;
	rm->rm_dirty = false;
	while ((node = TAILQ_FIRST(&rm->rm_changed)) != NULL) {
		ramfs_unmark(node);
	}
	t1 = mach_absolute_time();
	absolutetime_to_nanoseconds(t1 - t0, &ns);
	absolutetime_to_nanoseconds(io_abs, &io_ns);
	printf("ramfs-flash: commit %llu (%s, %s): %llu pages (writes %llu ms), %llu nodes, %llu KB of tree in %llu blocks, "
	    "%llu ms; %llu of %llu blocks used\n", f->gen, why, full ? "full" : "delta", pages, io_ns / 1000000, nodes,
	    s.bytes / 1024, s.count, ns / 1000000, f->used, f->nblocks);
	f->rf_committing = false;
	wakeup(&f->rf_committing);
	return 0;
}

static int
ramfs_flash_commit(struct ramfs_mount *rm, const char *why)
{
	int error;

	lck_mtx_lock(&rm->rm_lock);
	error = ramfs_flash_commit_locked(rm, why);
	lck_mtx_unlock(&rm->rm_lock);
	return error;
}

/* (the kernel about to hand back to the loader: drivers/board/ufs.c hakios_var_save_on_return) */
void hakios_ramfs_flash_commit(const char *why);
void
hakios_ramfs_flash_commit(const char *why)
{
	lck_mtx_lock(&ramfs_flash_mount_lock);
	if (ramfs_flash_mount != NULL) {
		(void)ramfs_flash_commit(ramfs_flash_mount, why);
	}
	lck_mtx_unlock(&ramfs_flash_mount_lock);
}

static void
ramfs_flash_thread(void *arg, __unused wait_result_t wr)
{
	struct ramfs_mount *rm = arg;
	struct ramfs_flash *f = rm->rm_flash;

	lck_mtx_lock(&rm->rm_lock);
	while (!f->stop) {
		struct timespec ts = { .tv_sec = ramfs_flash_secs ? ramfs_flash_secs : 30, .tv_nsec = 0 };

		(void)msleep(&f->chan, &rm->rm_lock, PRIBIO, "ramfs-flash", &ts);
		if (f->stop) {
			break;
		}
		(void)ramfs_flash_commit_locked(rm, "timer");
	}
	f->stopped = true;
	wakeup(&f->stopped);
	lck_mtx_unlock(&rm->rm_lock);
}

static int
ramfs_flash_sysctl_commit(__unused struct sysctl_oid *oidp, __unused void *arg1, __unused int arg2,
    struct sysctl_req *req)
{
	int value = 0, error = sysctl_handle_int(oidp, &value, 0, req);

	if (error || req->newptr == USER_ADDR_NULL) {
		return error;
	}
	if (value != 0) {
		int cerr = 0;

		lck_mtx_lock(&ramfs_flash_mount_lock);
		if (ramfs_flash_mount != NULL) {
			cerr = ramfs_flash_commit(ramfs_flash_mount, "sysctl");
		}
		lck_mtx_unlock(&ramfs_flash_mount_lock);
		return cerr;
	}
	return 0;
}
SYSCTL_PROC(_kern, OID_AUTO, ramfs_flash_commit, CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED, NULL, 0,
    ramfs_flash_sysctl_commit, "I", "ramfs on flash: commit now");

static int
ramfs_flash_sysctl_rcache(__unused struct sysctl_oid *oidp, __unused void *arg1, __unused int arg2,
    struct sysctl_req *req)
{
	char line[160];

	lck_mtx_lock(&ramfs_flash_mount_lock);
	if (ramfs_flash_mount == NULL || ramfs_flash_mount->rm_flash == NULL) {
		lck_mtx_unlock(&ramfs_flash_mount_lock);
		strlcpy(line, "none", sizeof(line));
	} else {
		struct ramfs_flash *f = ramfs_flash_mount->rm_flash;
		uint32_t pages = f->rcache_n;
		uint64_t hits = 0, misses = 0, ra = 0, ra_fail = 0;

		if (pages > 0) {
			lck_mtx_lock(&f->rcache_lock);
			hits = f->rcache_hits;
			misses = f->rcache_misses;
			ra = f->rcache_ra_pages;
			lck_mtx_unlock(&f->rcache_lock);
			ra_fail = __atomic_load_n(&f->rcache_ra_fail, __ATOMIC_RELAXED);
		}
		lck_mtx_unlock(&ramfs_flash_mount_lock);
		snprintf(line, sizeof(line), "pages=%u hits=%llu misses=%llu ra_pages=%llu ra_fail=%llu",
		    pages, hits, misses, ra, ra_fail);
	}
	return SYSCTL_OUT(req, line, strlen(line) + 1);
}
SYSCTL_PROC(_kern, OID_AUTO, ramfs_rcache_stats, CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED, NULL, 0,
    ramfs_flash_sysctl_rcache, "A", "ramfs on flash: clean block read cache stats");

/* ---- mount: the newest commit back ---- */

static int
rf_read_super(struct ramfs_flash *f, uint64_t slot, struct rf_super *out, bool *seen)
{
	struct rf_super *sb = f->scratch;

	if (rf_io(f, slot, f->scratch, false) != 0) {
		return EIO;
	}
	if (sb->magic != RF_MAGIC) {
		return ENOENT;
	}
	*seen = true;
	if (sb->sum != rf_sum(RF_SUM0, sb, offsetof(struct rf_super, sum)) ||
	    (sb->version != RF_VERSION && sb->version != RF_VERSION_DELTA) ||
	    sb->bsize != RF_BSIZE || sb->nblocks > f->nblocks || sb->meta_head < RF_FIRST ||
	    sb->meta_head >= f->nblocks || (sb->gen & 1) != slot) {
		printf("ramfs-flash: superblock %llu is damaged\n", slot);
		return EIO;
	}
	*out = *sb;
	return 0;
}

/* every node there is, freed: for a load that failed (directory entries may not name their nodes yet) */
static void
rf_drop_all(struct ramfs_mount *rm)
{
	for (uint32_t h = 0; h < RAMFS_HASH_SIZE; h++) {
		struct ramfs_node *node;

		while ((node = rm->rm_hash[h]) != NULL) {
			struct ramfs_dirent *de;

			while ((de = TAILQ_FIRST(&node->rn_entries)) != NULL) {
				TAILQ_REMOVE(&node->rn_entries, de, rd_link);
				ramfs_dirent_free(de);
			}
			node->rn_nentries = 0;
			if (node == rm->rm_root) {
				struct ramfs_xattr *xa;

				while ((xa = TAILQ_FIRST(&node->rn_xattrs)) != NULL) {
					TAILQ_REMOVE(&node->rn_xattrs, xa, rx_link);
					ramfs_xattr_free(xa);
				}
				rm->rm_pages -= ramfs_xattr_pages(node->rn_xattr_bytes);
				node->rn_xattr_bytes = 0;
				ramfs_hash_remove(rm, node);
				continue;
			}
			ramfs_node_free(node);
		}
	}
	ramfs_hash_insert(rm, rm->rm_root);
	/* (what the nodes' frees marked to free is nobody's) */
	bzero(rm->rm_flash->map, rm->rm_flash->words * 8);
	bzero(rm->rm_flash->pend, rm->rm_flash->words * 8);
	bzero(rm->rm_flash->meta[0], rm->rm_flash->words * 8);
	bzero(rm->rm_flash->meta[1], rm->rm_flash->words * 8);
	rf_set(rm->rm_flash->map, 0);
	rf_set(rm->rm_flash->map, 1);
	rf_recount(rm->rm_flash);
}

static struct ramfs_node *
rf_lookup(struct ramfs_mount *rm, uint64_t ino)
{
	struct ramfs_node *node;

	for (node = rm->rm_hash[ino & (RAMFS_HASH_SIZE - 1)]; node != NULL && node->rn_ino != ino; node = node->rn_hnext) {
	}
	return node;
}

/*
 * The next record of the stream. A node's newest record is the first read (the chain is read newest first):
 * one already there (the root once read) is read past, not taken.
 */
static int
rf_get_node(struct rf_stream *s, struct ramfs_mount *rm, const struct rf_desc *sb, uint32_t *magic, bool *root_read)
{
	struct ramfs_flash *f = rm->rm_flash;
	struct rf_node_rec r;
	struct ramfs_node *node;
	char name[RAMFS_MAX_NAME + 1];
	bool take;
	int error;

	if ((error = rf_get(s, magic, sizeof(*magic), sb)) != 0) {
		return error;
	}
	if (*magic == RF_REC_END) {
		return 0;
	}
	if (*magic != RF_REC_NODE) {
		return EIO;
	}
	r.magic = *magic;
	if ((error = rf_get(s, (uint8_t *)&r + sizeof(uint32_t), sizeof(r) - sizeof(uint32_t), sb)) != 0) {
		return error;
	}
	if (r.ino < RAMFS_ROOT_INO || r.ino >= rm->rm_next_ino ||
	    (r.type != VREG && r.type != VDIR && r.type != VLNK && r.type != VSOCK && r.type != VFIFO) ||
	    (r.ino == RAMFS_ROOT_INO && r.type != VDIR) ||
	    (r.type == VLNK && r.size > MAXPATHLEN) || (r.type == VREG && r.size > RAMFS_MAX_FILE)) {
		return EIO;
	}
	take = r.ino == RAMFS_ROOT_INO ? !*root_read : rf_lookup(rm, r.ino) == NULL;
	if (!take) {
		/* (a newer stream had this node: its record read past, checked as far as its lengths go) */
		if (r.type == VLNK && (error = rf_skip(s, r.size, sb)) != 0) {
			return error;
		}
		for (uint32_t i = 0; i < r.nxattr; i++) {
			struct rf_xattr_rec x;

			if ((error = rf_get(s, &x, sizeof(x), sb)) != 0) {
				return error;
			}
			if (x.namelen == 0 || x.namelen > XATTR_MAXNAMELEN || x.size > RAMFS_MAX_XATTR) {
				return EIO;
			}
			if ((error = rf_skip(s, (uint64_t)x.namelen + x.size, sb)) != 0) {
				return error;
			}
		}
		for (uint64_t i = 0; (r.type == VDIR || r.type == VREG) && i < r.nitems; i++) {
			if (r.type == VDIR) {
				struct rf_dirent_rec d;

				if ((error = rf_get(s, &d, sizeof(d), sb)) != 0) {
					return error;
				}
				if (d.namelen == 0 || d.namelen > RAMFS_MAX_NAME || (error = rf_skip(s, d.namelen, sb)) != 0) {
					return error ? error : EIO;
				}
			} else {
				struct rf_run_rec run;

				if ((error = rf_get(s, &run, sizeof(run), sb)) != 0) {
					return error;
				}
			}
		}
		return 0;
	}
	if (r.ino == RAMFS_ROOT_INO) {
		node = rm->rm_root;
		*root_read = true;
	} else {
		node = ramfs_node_alloc(rm, (enum vtype)r.type, NULL);
		node->rn_ino = r.ino;
		rm->rm_nodes++;
		ramfs_hash_insert(rm, node);
	}
	node->rn_mode = r.mode & ALLPERMS;
	node->rn_uid = r.uid;
	node->rn_gid = r.gid;
	node->rn_bsdflags = r.bsdflags;
	node->rn_dpclass = r.dpclass;
	node->rn_nlink = r.type == VDIR ? r.nlink : 0;    /* (a file's: counted again from the entries naming it) */
	node->rn_atime = (struct timespec){ r.t[0], r.t[1] };
	node->rn_mtime = (struct timespec){ r.t[2], r.t[3] };
	node->rn_ctime = (struct timespec){ r.t[4], r.t[5] };
	node->rn_btime = (struct timespec){ r.t[6], r.t[7] };
	node->rn_cookies = r.cookies;
	if (r.type == VLNK) {
		node->rn_size = r.size;
		node->rn_target = kalloc_data(r.size + 1, Z_WAITOK | Z_NOFAIL);
		node->rn_target[r.size] = '\0';
		if ((error = rf_get(s, node->rn_target, (size_t)r.size, sb)) != 0) {
			return error;
		}
	}
	for (uint32_t i = 0; i < r.nxattr; i++) {
		struct rf_xattr_rec x;
		struct ramfs_xattr *xa;

		if ((error = rf_get(s, &x, sizeof(x), sb)) != 0) {
			return error;
		}
		if (x.namelen == 0 || x.namelen > XATTR_MAXNAMELEN ||
		    node->rn_xattr_bytes + x.namelen + x.size > RAMFS_MAX_XATTR) {
			return EIO;
		}
		xa = kalloc_type(struct ramfs_xattr, Z_WAITOK | Z_ZERO | Z_NOFAIL);
		xa->rx_name = kalloc_data(x.namelen + 1, Z_WAITOK | Z_NOFAIL);
		xa->rx_namelen = x.namelen;
		xa->rx_name[x.namelen] = '\0';
		xa->rx_size = x.size;
		xa->rx_data = x.size ? kalloc_data(x.size, Z_WAITOK | Z_NOFAIL) : NULL;
		TAILQ_INSERT_TAIL(&node->rn_xattrs, xa, rx_link);
		rm->rm_pages -= ramfs_xattr_pages(node->rn_xattr_bytes);
		node->rn_xattr_bytes += x.namelen + x.size;
		rm->rm_pages += ramfs_xattr_pages(node->rn_xattr_bytes);
		if ((error = rf_get(s, xa->rx_name, x.namelen, sb)) != 0 ||
		    (x.size && (error = rf_get(s, xa->rx_data, x.size, sb)) != 0)) {
			return error;
		}
	}
	if (r.type == VDIR) {
		for (uint64_t i = 0; i < r.nitems; i++) {
			struct rf_dirent_rec d;
			struct ramfs_dirent *de;

			if ((error = rf_get(s, &d, sizeof(d), sb)) != 0) {
				return error;
			}
			if (d.namelen == 0 || d.namelen > RAMFS_MAX_NAME || d.ino < RAMFS_ROOT_INO) {
				return EIO;
			}
			if ((error = rf_get(s, name, d.namelen, sb)) != 0) {
				return error;
			}
			de = ramfs_dirent_alloc(name, d.namelen);
			de->rd_node = (struct ramfs_node *)(uintptr_t)d.ino;    /* (the number, until every node is there) */
			de->rd_cookie = d.cookie;
			TAILQ_INSERT_TAIL(&node->rn_entries, de, rd_link);
			node->rn_nentries++;
		}
	} else if (r.type == VREG) {
		uint64_t need = (r.size + PAGE_MASK) / PAGE_SIZE, want = 4;

		node->rn_size = r.size;
		if (need != 0) {
			while (want < need) {
				want *= 2;
			}
			node->rn_pages = ramfs_slots_new(rm, want, Z_WAITOK);
			if (node->rn_pages == NULL) {
				printf("ramfs-flash: inode %llu: no memory for a table of %llu slots\n", r.ino, want);
				return ENOMEM;
			}
			node->rn_nslots = want;
			ramfs_slots_charge(rm, 0, want);
		}
		for (uint64_t i = 0; i < r.nitems; i++) {
			struct rf_run_rec run;
			uint64_t *b = node->rn_nslots ? RAMFS_BLKS(node) : NULL;

			if ((error = rf_get(s, &run, sizeof(run), sb)) != 0) {
				return error;
			}
			if (run.count == 0 || run.index + run.count > need || run.index + run.count < run.index ||
			    run.block < RF_FIRST || run.block + run.count > f->nblocks || run.block + run.count < run.block) {
				return EIO;
			}
			for (uint64_t k = 0; k < run.count; k++) {
				if (rf_test(f->map, run.block + k)) {
					/* named twice: the second name gets a hole, never a block another file may change */
					printf("ramfs-flash: inode %llu: block %llu is another's too\n", r.ino, run.block + k);
					continue;
				}
				rf_set(f->map, run.block + k);
				b[run.index + k] = run.block + k;
			}
		}
	}
	return 0;
}

/*
 * One stream of the chain into the mount: its records (each node's newest, the chain being read newest first),
 * then its own blocks marked in use -- before any older stream's records, which may name a block since given to
 * a newer stream. A delta's first record says which stream came before it (*prev).
 */
static int
rf_load_stream(struct ramfs_mount *rm, const struct rf_desc *d, bool delta, struct rf_prev_rec *prev, bool *root_read)
{
	struct ramfs_flash *f = rm->rm_flash;
	struct rf_stream s;
	uint32_t magic = 0;
	uint64_t records = 0;
	int error;

	bzero(&s, sizeof(s));
	s.f = f;
	s.hdr = f->mbuf;
	s.sum = RF_SUM0;
	s.blk = d->head;
	s.count = 1;
	if (d->head < RF_FIRST || d->head >= f->nblocks || d->count == 0) {
		return EIO;
	}
	error = rf_io(f, d->head, f->mbuf, false);
	if (!error && (s.hdr->magic != RF_MMAGIC || s.hdr->gen != d->gen || s.hdr->seq != 0 || s.hdr->len > RF_MPAY)) {
		error = EIO;
	}
	if (!error && delta) {
		error = rf_get(&s, prev, sizeof(*prev), d);
		if (!error && (prev->magic != RF_REC_PREV || (prev->kind != RF_KIND_FULL && prev->kind != RF_KIND_DELTA) ||
		    prev->d.gen >= d->gen || prev->d.gen == 0)) {
			error = EIO;
		}
	}
	while (!error) {
		error = rf_get_node(&s, rm, d, &magic, root_read);
		if (!error && magic == RF_REC_END) {
			break;
		}
		records++;
	}
	if (!error && (s.sum != d->sum || s.bytes != d->bytes || s.count != d->count || records != d->nodes)) {
		error = EIO;
	}
	if (error) {
		printf("ramfs-flash: the stream of generation %llu does not read back (%d, %llu records)\n", d->gen, error,
		    records);
		return error;
	}
	/* the stream's own blocks: in use while the chain is */
	for (uint64_t b = d->head, n = 0; n < d->count; n++) {
		if (rf_test(f->map, b)) {
			printf("ramfs-flash: block %llu of the stream of generation %llu is named twice\n", b, d->gen);
			return EIO;
		}
		rf_set(f->map, b);
		rf_set(f->meta[0], b);
		if (n + 1 < d->count) {
			if (rf_io(f, b, f->mbuf, false) != 0) {
				return EIO;
			}
			b = ((struct rf_mhdr *)f->mbuf)->next;
			if (b < RF_FIRST || b >= f->nblocks) {
				return EIO;
			}
		}
	}
	return 0;
}

/* the tree of superblock `sb` (its chain: deltas, newest first, then the full stream) into the (empty) mount */
static int
rf_load(struct ramfs_mount *rm, const struct rf_super *sb)
{
	struct ramfs_flash *f = rm->rm_flash;
	struct rf_desc d = {
		.head = sb->meta_head, .count = sb->meta_count, .bytes = sb->meta_bytes, .sum = sb->meta_sum,
		.nodes = sb->nodes, .gen = sb->gen,
	};
	struct rf_prev_rec prev;
	bool delta = sb->version == RF_VERSION_DELTA, root_read = false;
	uint64_t orphans = 0, cut, nodes, delta_blocks = 0, meta_bytes = 0;
	uint32_t ndeltas = 0;
	int error = 0;

	bzero(f->map, f->words * 8);
	bzero(f->meta[0], f->words * 8);
	bzero(f->meta[1], f->words * 8);
	rf_set(f->map, 0);
	rf_set(f->map, 1);
	rm->rm_next_ino = sb->next_ino;
	f->newest = d;
	for (;;) {
		error = rf_load_stream(rm, &d, delta, &prev, &root_read);
		if (error) {
			break;
		}
		meta_bytes += d.bytes;
		if (!delta) {
			break;
		}
		ndeltas++;
		delta_blocks += d.count;
		if (ndeltas > RF_MAX_DELTAS) {
			printf("ramfs-flash: the chain of generation %llu is longer than %u deltas\n", sb->gen, RF_MAX_DELTAS);
			error = EIO;
			break;
		}
		delta = prev.kind == RF_KIND_DELTA;
		d = prev.d;
	}
	if (!error && !root_read) {
		error = EIO;                    /* (every full stream has the root) */
	}
	if (error) {
		printf("ramfs-flash: the tree of generation %llu does not read back (%d)\n", sb->gen, error);
		rf_drop_all(rm);
		rm->rm_next_ino = RAMFS_ROOT_INO + 1;
		bzero(&f->newest, sizeof(f->newest));
		return error;
	}
	f->full = d;
	f->ndeltas = ndeltas;
	f->delta_blocks = delta_blocks;
	nodes = rm->rm_nodes;

	/* every entry to its node; a file's links counted again; a directory's parent */
	for (uint32_t h = 0; h < RAMFS_HASH_SIZE; h++) {
		for (struct ramfs_node *dir = rm->rm_hash[h]; dir != NULL; dir = dir->rn_hnext) {
			struct ramfs_dirent *de, *next;

			if (dir->rn_type != VDIR) {
				continue;
			}
			for (de = TAILQ_FIRST(&dir->rn_entries); de != NULL; de = next) {
				struct ramfs_node *child = rf_lookup(rm, (uint64_t)(uintptr_t)de->rd_node);

				next = TAILQ_NEXT(de, rd_link);
				if (child == NULL || child == rm->rm_root || (child->rn_type == VDIR && child->rn_parent != NULL)) {
					printf("ramfs-flash: an entry of directory %llu names nothing it may (%llu)\n", dir->rn_ino,
					    (uint64_t)(uintptr_t)de->rd_node);
					TAILQ_REMOVE(&dir->rn_entries, de, rd_link);
					dir->rn_nentries--;
					ramfs_dirent_free(de);
					continue;
				}
				de->rd_node = child;
				if (child->rn_type == VDIR) {
					child->rn_parent = dir;
				} else {
					child->rn_nlink++;
				}
			}
		}
	}
	rm->rm_root->rn_parent = rm->rm_root;

	/* what nothing names (a directory without a parent, then a file without a link): gone (deleted since its record) */
	do {
		cut = 0;
		for (uint32_t h = 0; h < RAMFS_HASH_SIZE; h++) {
			struct ramfs_node *node, *next;

			for (node = rm->rm_hash[h]; node != NULL; node = next) {
				next = node->rn_hnext;
				if (node->rn_type == VDIR && node->rn_parent == NULL && node != rm->rm_root) {
					struct ramfs_dirent *de;

					while ((de = TAILQ_FIRST(&node->rn_entries)) != NULL) {
						TAILQ_REMOVE(&node->rn_entries, de, rd_link);
						if (de->rd_node->rn_type == VDIR) {
							de->rd_node->rn_parent = NULL;
						} else {
							de->rd_node->rn_nlink--;
						}
						ramfs_dirent_free(de);
					}
					node->rn_nentries = 0;
					ramfs_node_free(node);
					cut++;
				}
			}
		}
		orphans += cut;
	} while (cut != 0);
	for (uint32_t h = 0; h < RAMFS_HASH_SIZE; h++) {
		struct ramfs_node *node, *next;

		for (node = rm->rm_hash[h]; node != NULL; node = next) {
			next = node->rn_hnext;
			if (node->rn_type != VDIR && node->rn_nlink == 0) {
				ramfs_node_free(node);
				orphans++;
			}
		}
	}
	/* (what the dropped nodes gave back is free once the next commit is down, as any other block no node names) */
	rf_recount(f);
	f->gen = sb->gen;
	f->last_meta = f->full.count + f->delta_blocks;
	printf("ramfs-flash: generation %llu back: %llu nodes (%llu without a name dropped), %llu KB of tree in %u "
	    "delta(s) and a full stream, %llu of %llu blocks used\n", sb->gen, nodes - orphans, orphans, meta_bytes / 1024,
	    ndeltas, f->used, f->nblocks);
	return 0;
}

static void ramfs_flash_free(struct ramfs_mount *rm);

/* The mount's device and its last commit. 0: a flash mount; else an error (nothing of it kept). */
static int
ramfs_flash_open(struct ramfs_mount *rm, const char *kind)
{
	struct ramfs_flash *f;
	struct rf_super sb[2];
	bool seen = false, ok[2];
	uint64_t bytes;
	int error = 0;

	lck_mtx_lock(&ramfs_flash_mount_lock);
	if (ramfs_flash_mount != NULL) {
		lck_mtx_unlock(&ramfs_flash_mount_lock);
		printf("ramfs-flash: one flash mount at a time\n");
		return EBUSY;
	}
	lck_mtx_unlock(&ramfs_flash_mount_lock);
	uint64_t base = 0;
	int dev;

	if (strcmp(kind, "vblk") == 0) {
		dev = RF_DEV_VBLK;
		bytes = hakios_vblk_bytes();
	} else if (strcmp(kind, "ufs") == 0) {
		/* darwin past what a write may not reach (the DSU image: past the system image); ufs=2 ufs_write=1 */
		dev = RF_DEV_UFS;
		base = hakios_ufs_store_first();
		bytes = hakios_ufs_store_bytes();
		if (base == 0 || bytes <= base || base % RF_BSIZE != 0) {
			printf("ramfs-flash: device ufs: darwin takes no writes (ufs=2 ufs_write=1, and a loader that offers it)\n");
			return ENXIO;
		}
		bytes -= base;
	} else {
		printf("ramfs-flash: no device \"%s\" (vblk: the virtio disk; ufs: darwin)\n", kind);
		return ENODEV;
	}
	if (bytes / RF_BSIZE < 64) {
		printf("ramfs-flash: device %s: %llu bytes, too small or absent\n", kind, bytes);
		return ENXIO;
	}
	f = kalloc_type(struct ramfs_flash, Z_WAITOK | Z_ZERO | Z_NOFAIL);
	f->dev = dev;
	f->kind = dev == RF_DEV_UFS ? "ufs" : "vblk";
	f->base = base;
	f->shown_extra = base / RF_BSIZE;       /* (the whole file told as the volume: the system image as used) */
	f->nblocks = bytes / RF_BSIZE;
	f->words = (f->nblocks + 63) / 64;
	f->map = kalloc_data(f->words * 8, Z_WAITOK | Z_ZERO);
	f->pend = kalloc_data(f->words * 8, Z_WAITOK | Z_ZERO);
	f->meta[0] = kalloc_data(f->words * 8, Z_WAITOK | Z_ZERO);
	f->meta[1] = kalloc_data(f->words * 8, Z_WAITOK | Z_ZERO);
	f->scratch = ramfs_page_alloc(true);
	f->mbuf = ramfs_page_alloc(true);
	f->batch = kalloc_data((size_t)RF_BATCH * RF_BSIZE, Z_WAITOK);
	f->ents = kalloc_data(RF_BATCH * sizeof(struct rf_ent), Z_WAITOK | Z_ZERO);
	if (f->map == NULL || f->pend == NULL || f->meta[0] == NULL || f->meta[1] == NULL || f->scratch == NULL ||
	    f->mbuf == NULL || f->batch == NULL || f->ents == NULL) {
		printf("ramfs-flash: no memory for the maps of %llu blocks\n", f->nblocks);
		rm->rm_flash = f;
		ramfs_flash_free(rm);
		return ENOMEM;
	}
	f->dirty_max = MIN(rm->rm_max_pages / 2, (uint64_t)(256u << 20) / PAGE_SIZE);
	rm->rm_flash = f;
	rf_set(f->map, 0);
	rf_set(f->map, 1);
	f->used = 2;

	ok[0] = rf_read_super(f, 0, &sb[0], &seen) == 0;
	ok[1] = rf_read_super(f, 1, &sb[1], &seen) == 0;
	for (int tries = 0; tries < 2; tries++) {
		int pick = ok[0] && (!ok[1] || sb[0].gen > sb[1].gen) ? 0 : (ok[1] ? 1 : -1);

		if (pick < 0) {
			break;
		}
		error = rf_load(rm, &sb[pick]);
		if (error == 0) {
			struct ramfs_node *node;

			/* (the nodes the load made marked themselves: nothing has changed since this commit) */
			while ((node = TAILQ_FIRST(&rm->rm_changed)) != NULL) {
				ramfs_unmark(node);
			}
			rm->rm_dirty = false;
			break;
		}
		ok[pick] = false;               /* the older one, then */
	}
	if (!ok[0] && !ok[1]) {
		if (seen) {
			printf("ramfs-flash: device %s has a store and no commit of it reads back: not mounted "
			    "(nothing written)\n", kind);
			ramfs_flash_free(rm);
			return EIO;
		}
		printf("ramfs-flash: device %s: a new store (%llu blocks of %u KB)\n", kind, f->nblocks, RF_BSIZE / 1024);
		rm->rm_dirty = true;            /* (the first commit makes it) */
	}
	rf_rcache_init(f);
	lck_mtx_lock(&ramfs_flash_mount_lock);
	ramfs_flash_mount = rm;
	lck_mtx_unlock(&ramfs_flash_mount_lock);
	/* the whole storage iOS is given, as its Capacity (drivers/iokit/GenericARMPE.cpp) */
	(void)hakios_disk0_publish((f->nblocks + f->shown_extra) * RF_BSIZE);
	{
		thread_t th;

		if (kernel_thread_start(ramfs_flash_thread, rm, &th) == KERN_SUCCESS) {
			thread_deallocate(th);
		} else {
			f->stopped = true;
		}
	}
	return 0;
}

/* unmount: the thread stopped, a last commit, the device let go. The tree is still there. */
static void
ramfs_flash_close(struct ramfs_mount *rm)
{
	struct ramfs_flash *f = rm->rm_flash;

	lck_mtx_lock(&rm->rm_lock);
	f->stop = true;
	wakeup(&f->chan);
	while (!f->stopped) {
		(void)msleep(&f->stopped, &rm->rm_lock, PRIBIO, "ramfs-flash-stop", NULL);
	}
	(void)ramfs_flash_commit_locked(rm, "unmount");
	lck_mtx_unlock(&rm->rm_lock);
	lck_mtx_lock(&ramfs_flash_mount_lock);
	ramfs_flash_mount = NULL;
	lck_mtx_unlock(&ramfs_flash_mount_lock);
}

static void
ramfs_flash_free(struct ramfs_mount *rm)
{
	struct ramfs_flash *f = rm->rm_flash;

	kfree_data(f->map, f->words * 8);
	kfree_data(f->pend, f->words * 8);
	kfree_data(f->meta[0], f->words * 8);
	kfree_data(f->meta[1], f->words * 8);
	if (f->scratch != NULL) {
		ramfs_page_free(f->scratch);
	}
	if (f->mbuf != NULL) {
		ramfs_page_free(f->mbuf);
	}
	kfree_data(f->batch, (size_t)RF_BATCH * RF_BSIZE);
	kfree_data(f->ents, RF_BATCH * sizeof(struct rf_ent));
	if (f->rcache_ents != NULL) {
		kfree_data(f->rcache_ents, (size_t)f->rcache_n * sizeof(struct rf_rcache_ent));
	}
	if (f->rcache_buckets != NULL) {
		kfree_data(f->rcache_buckets, (size_t)(f->rcache_mask + 1u) * sizeof(int32_t));
	}
	if (f->rcache_ra_pool != 0) {
		rf_pool_free(f->rcache_ra_pool, RF_RA_POOL_N * RF_READ_BATCH);
	}
	if (f->rcache_pool != 0) {
		rf_pool_free(f->rcache_pool, f->rcache_n);
	}
	if (f->rcache_lock_inited) {
		lck_mtx_destroy(&f->rcache_lock, &ramfs_lck_grp);
	}
	kfree_type(struct ramfs_flash, f);
	rm->rm_flash = NULL;
}
