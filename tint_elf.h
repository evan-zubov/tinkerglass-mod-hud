/*
 * tint_elf.h - look up the byte size of a loaded ELF object symbol by address.
 * Embedded Wizard bitmap resources are compiled as global uint32 arrays; the dynamic
 * symbol table carries their exact byte length, which the XBmpRes descriptor lacks.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef EVAN_ZUBOV_HUD_TINT_ELF_H
#define EVAN_ZUBOV_HUD_TINT_ELF_H

#include <elf.h>
#include <link.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#ifndef DT_GNU_HASH
#define DT_GNU_HASH 0x6ffffef5
#endif
#ifndef PF_R
#define PF_R 0x4
#endif
#ifndef TINT_ELF_ITERATE
#define TINT_ELF_ITERATE dl_iterate_phdr
#endif

typedef struct {
    const void *addr;
    size_t size;
} tint_elf_query;

static int tint_elf_load_bounds(const struct dl_phdr_info *info, const ElfW(Phdr) *ph,
                                uintptr_t *lo, uintptr_t *hi) {
    if (ph->p_type != PT_LOAD) return 0;
    uintptr_t bias = (uintptr_t)info->dlpi_addr;
    uintptr_t vaddr = (uintptr_t)ph->p_vaddr;
    uintptr_t memsz = (uintptr_t)ph->p_memsz;
    if (vaddr > UINTPTR_MAX - bias) return 0;
    uintptr_t start = bias + vaddr;
    if (memsz > UINTPTR_MAX - start) return 0;
    *lo = start;
    *hi = start + memsz;
    return 1;
}

static int tint_elf_in_loads(const struct dl_phdr_info *info, uintptr_t addr) {
    for (unsigned i = 0; i < info->dlpi_phnum; i++) {
        uintptr_t lo, hi;
        if (!tint_elf_load_bounds(info, &info->dlpi_phdr[i], &lo, &hi)) continue;
        if (addr >= lo && addr < hi) return 1;
    }
    return 0;
}

/* True only when the whole [addr, addr + size) range is inside one readable PT_LOAD segment. */
static int tint_elf_readable_range(const struct dl_phdr_info *info, uintptr_t addr, size_t size) {
    if (!size || (uintptr_t)size > UINTPTR_MAX - addr) return 0;
    uintptr_t end = addr + (uintptr_t)size;
    for (unsigned i = 0; i < info->dlpi_phnum; i++) {
        const ElfW(Phdr) *ph = &info->dlpi_phdr[i];
        if (ph->p_type != PT_LOAD || !(ph->p_flags & PF_R)) continue;
        uintptr_t lo, hi;
        if (!tint_elf_load_bounds(info, ph, &lo, &hi)) continue;
        if (addr >= lo && end <= hi) return 1;
    }
    return 0;
}

static int tint_elf_read_u32(const struct dl_phdr_info *info, uintptr_t addr, uint32_t *out) {
    if (!tint_elf_readable_range(info, addr, sizeof *out)) return 0;
    memcpy(out, (const void *)addr, sizeof *out);
    return 1;
}

/* Bionic leaves PT_DYNAMIC pointers unrelocated while glibc relocates them in place; accept
 * whichever form falls inside a PT_LOAD segment of this object. */
static uintptr_t tint_elf_dptr(const struct dl_phdr_info *info, ElfW(Addr) raw) {
    if (!raw) return 0;
    uintptr_t v = (uintptr_t)raw;
    if (tint_elf_in_loads(info, v)) return v;
    uintptr_t bias = (uintptr_t)info->dlpi_addr;
    if (v > UINTPTR_MAX - bias) return 0;
    uintptr_t rel = v + bias;
    return tint_elf_in_loads(info, rel) ? rel : 0;
}

/* Number of entries in the SysV hash's dynamic symbol table (nchain), after validating its
 * complete hash table. */
static size_t tint_elf_sysv_count(const struct dl_phdr_info *info, uintptr_t addr) {
    if (!addr || addr > UINTPTR_MAX - 4) return 0;
    uint32_t nbucket = 0, nchain = 0;
    if (!tint_elf_read_u32(info, addr, &nbucket)) return 0;
    if (!tint_elf_read_u32(info, addr + 4, &nchain)) return 0;
    if (!nchain) return 0;
    uint64_t total = 8u + (uint64_t)nbucket * 4u + (uint64_t)nchain * 4u;
    if (total > (uint64_t)SIZE_MAX) return 0;
    if (!tint_elf_readable_range(info, addr, (size_t)total)) return 0;
    return (size_t)nchain;
}

/* Number of dynamic symbols from a GNU hash table, after validating its header, bloom
 * filter, buckets and walked chains against readable ELF segments. */
static size_t tint_elf_gnu_count(const struct dl_phdr_info *info, uintptr_t addr) {
    if (!addr) return 0;
    if (!tint_elf_readable_range(info, addr, 4u * sizeof(uint32_t))) return 0;
    uint32_t nbuckets = 0, symoff = 0, bloom_sz = 0;
    if (!tint_elf_read_u32(info, addr, &nbuckets)) return 0;
    if (!tint_elf_read_u32(info, addr + 4, &symoff)) return 0;
    if (!tint_elf_read_u32(info, addr + 8, &bloom_sz)) return 0;
    if (!nbuckets || !symoff || !bloom_sz) return 0;
    uint64_t bloom_bytes = (uint64_t)bloom_sz * sizeof(ElfW(Addr));
    uint64_t prefix = 16u + bloom_bytes + (uint64_t)nbuckets * 4u;
    if (prefix > (uint64_t)SIZE_MAX) return 0;
    if (!tint_elf_readable_range(info, addr, (size_t)prefix)) return 0;
    if (bloom_bytes > (uint64_t)(UINTPTR_MAX - addr)) return 0;
    uintptr_t buckets_addr = addr + 16u + (uintptr_t)bloom_bytes;
    uint64_t buckets_bytes = (uint64_t)nbuckets * 4u;
    if (buckets_bytes > (uint64_t)(UINTPTR_MAX - buckets_addr)) return 0;
    uint32_t max_idx = 0;
    for (uint32_t i = 0; i < nbuckets; i++) {
        uint32_t b = 0;
        if (!tint_elf_read_u32(info, buckets_addr + (uintptr_t)i * 4u, &b)) return 0;
        if (b > max_idx) max_idx = b;
    }
    if (max_idx < symoff) return (size_t)symoff;
    uint64_t chains_off = 16u + bloom_bytes + buckets_bytes;
    if (chains_off > (uint64_t)(UINTPTR_MAX - addr)) return 0;
    uintptr_t chains_addr = addr + (uintptr_t)chains_off;
    uint32_t idx = max_idx;
    for (uint32_t steps = 0; steps < (1u << 24); steps++) {
        if (idx < symoff) return 0;
        uint64_t off = (uint64_t)(idx - symoff) * 4u;
        if (off > (uint64_t)(UINTPTR_MAX - chains_addr)) return 0;
        uint32_t ch = 0;
        if (!tint_elf_read_u32(info, chains_addr + (uintptr_t)off, &ch)) return 0;
        if (idx == UINT32_MAX) return 0;
        idx++;
        if (ch & 1u) return (size_t)idx;
    }
    return 0;
}

static int tint_elf_find_cb(struct dl_phdr_info *info, size_t size, void *data) {
    (void)size;
    tint_elf_query *q = (tint_elf_query *)data;
    uintptr_t target = (uintptr_t)q->addr;
    if (!tint_elf_in_loads(info, target)) return 0;

    uintptr_t dyn_addr = 0;
    size_t dyn_size = 0;
    for (unsigned i = 0; i < info->dlpi_phnum; i++) {
        const ElfW(Phdr) *ph = &info->dlpi_phdr[i];
        if (ph->p_type != PT_DYNAMIC) continue;
        uintptr_t bias = (uintptr_t)info->dlpi_addr;
        uintptr_t vaddr = (uintptr_t)ph->p_vaddr;
        if (vaddr > UINTPTR_MAX - bias) return 0;
        dyn_addr = bias + vaddr;
        if ((uintptr_t)ph->p_memsz > (uintptr_t)SIZE_MAX) return 0;
        dyn_size = (size_t)ph->p_memsz;
        break;
    }
    if (!dyn_addr || dyn_size < sizeof(ElfW(Dyn))) return 0;
    if (!tint_elf_readable_range(info, dyn_addr, dyn_size)) return 0;

    uintptr_t symtab_addr = 0, gnu_addr = 0, sysv_addr = 0;
    size_t syment = sizeof(ElfW(Sym));
    size_t entries = dyn_size / sizeof(ElfW(Dyn));
    int terminated = 0;
    for (size_t i = 0; i < entries; i++) {
        ElfW(Dyn) d;
        memcpy(&d, (const void *)(dyn_addr + i * sizeof d), sizeof d);
        if (d.d_tag == DT_NULL) {
            terminated = 1;
            break;
        }
        switch (d.d_tag) {
        case DT_SYMTAB:
            symtab_addr = tint_elf_dptr(info, d.d_un.d_ptr);
            break;
        case DT_SYMENT:
            syment = (size_t)d.d_un.d_val;
            break;
        case DT_GNU_HASH:
            gnu_addr = tint_elf_dptr(info, d.d_un.d_ptr);
            break;
        case DT_HASH:
            sysv_addr = tint_elf_dptr(info, d.d_un.d_ptr);
            break;
        default:
            break;
        }
    }
    if (!terminated || !symtab_addr || syment != sizeof(ElfW(Sym))) return 0;

    size_t count = 0;
    if (sysv_addr) count = tint_elf_sysv_count(info, sysv_addr);
    if (!count && gnu_addr) count = tint_elf_gnu_count(info, gnu_addr);
    if (count < 2 || count > SIZE_MAX / sizeof(ElfW(Sym))) return 0;
    if (!tint_elf_readable_range(info, symtab_addr, count * sizeof(ElfW(Sym)))) return 0;

    for (size_t i = 1; i < count; i++) {
        ElfW(Sym) s;
        memcpy(&s, (const void *)(symtab_addr + i * sizeof s), sizeof s);
        if (s.st_shndx == SHN_UNDEF || !s.st_size) continue;
        unsigned type = (unsigned)(s.st_info & 0xfu);
        if (type != STT_OBJECT && type != STT_NOTYPE) continue;
        uintptr_t at;
        if (s.st_shndx == SHN_ABS) at = (uintptr_t)s.st_value;
        else if (s.st_value) {
            uintptr_t bias = (uintptr_t)info->dlpi_addr;
            if ((uintptr_t)s.st_value > UINTPTR_MAX - bias) continue;
            at = bias + (uintptr_t)s.st_value;
        } else continue;
        if (at != target) continue;
        if (!tint_elf_readable_range(info, at, (size_t)s.st_size)) continue;
        q->size = (size_t)s.st_size;
        return 1;
    }
    return 0;
}

/* Byte size of the defined data symbol starting exactly at `addr`, or 0 if unavailable. */
static size_t tint_elf_addr_size(const void *addr) {
    if (!addr) return 0;
    tint_elf_query q = { addr, 0 };
    TINT_ELF_ITERATE(tint_elf_find_cb, &q);
    return q.size;
}

#endif /* EVAN_ZUBOV_HUD_TINT_ELF_H */
