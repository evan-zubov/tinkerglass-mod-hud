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

#ifndef DT_GNU_HASH
#define DT_GNU_HASH 0x6ffffef5
#endif

typedef struct {
    const void *addr;
    size_t size;
} tint_elf_query;

static int tint_elf_in_loads(const struct dl_phdr_info *info, uintptr_t addr) {
    for (unsigned i = 0; i < info->dlpi_phnum; i++) {
        const ElfW(Phdr) *ph = &info->dlpi_phdr[i];
        if (ph->p_type != PT_LOAD) continue;
        uintptr_t lo = (uintptr_t)info->dlpi_addr + (uintptr_t)ph->p_vaddr;
        uintptr_t hi = lo + (uintptr_t)ph->p_memsz;
        if (hi >= lo && addr >= lo && addr < hi) return 1;
    }
    return 0;
}

/* Bionic leaves PT_DYNAMIC pointers unrelocated while glibc relocates them in place; accept
 * whichever form falls inside a PT_LOAD segment of this object. */
static uintptr_t tint_elf_dptr(const struct dl_phdr_info *info, ElfW(Addr) raw) {
    if (!raw) return 0;
    uintptr_t v = (uintptr_t)raw;
    if (tint_elf_in_loads(info, v)) return v;
    uintptr_t rel = v + (uintptr_t)info->dlpi_addr;
    return tint_elf_in_loads(info, rel) ? rel : 0;
}

/* Number of entries in the dynamic symbol table (DT_HASH nchain or DT_GNU_HASH chains). */
static size_t tint_elf_sym_count(const uint32_t *gnu, const uint32_t *sysv) {
    if (sysv) return sysv[1];
    if (!gnu) return 0;
    uint32_t nbuckets = gnu[0], symoff = gnu[1], bloom_sz = gnu[2];
    if (!nbuckets || !bloom_sz) return 0;
    const ElfW(Addr) *bloom = (const ElfW(Addr) *)(const void *)(gnu + 4);
    const uint32_t *buckets = (const uint32_t *)(const void *)(bloom + bloom_sz);
    const uint32_t *chains = buckets + nbuckets;
    uint32_t max_idx = 0;
    for (uint32_t i = 0; i < nbuckets; i++)
        if (buckets[i] > max_idx) max_idx = buckets[i];
    if (max_idx < symoff) return symoff;
    uint32_t idx = max_idx;
    for (uint32_t steps = 0; steps < (1u << 24); steps++) {
        uint32_t ch = chains[idx - symoff];
        idx++;
        if (ch & 1u) return idx;
    }
    return 0;
}

static int tint_elf_find_cb(struct dl_phdr_info *info, size_t size, void *data) {
    (void)size;
    tint_elf_query *q = (tint_elf_query *)data;
    uintptr_t target = (uintptr_t)q->addr;
    if (!tint_elf_in_loads(info, target)) return 0;

    const ElfW(Dyn) *dyn = NULL;
    for (unsigned i = 0; i < info->dlpi_phnum; i++) {
        if (info->dlpi_phdr[i].p_type == PT_DYNAMIC) {
            dyn = (const ElfW(Dyn) *)(uintptr_t)(info->dlpi_addr + info->dlpi_phdr[i].p_vaddr);
            break;
        }
    }
    if (!dyn) return 0;

    const ElfW(Sym) *symtab = NULL;
    const uint32_t *gnu = NULL, *sysv = NULL;
    size_t syment = sizeof(ElfW(Sym));
    for (const ElfW(Dyn) *d = dyn; d->d_tag != DT_NULL; d++) {
        switch (d->d_tag) {
        case DT_SYMTAB:
            symtab = (const ElfW(Sym) *)tint_elf_dptr(info, d->d_un.d_ptr);
            break;
        case DT_SYMENT:
            syment = (size_t)d->d_un.d_val;
            break;
        case DT_GNU_HASH:
            gnu = (const uint32_t *)tint_elf_dptr(info, d->d_un.d_ptr);
            break;
        case DT_HASH:
            sysv = (const uint32_t *)tint_elf_dptr(info, d->d_un.d_ptr);
            break;
        default:
            break;
        }
    }
    if (!symtab || syment != sizeof(ElfW(Sym))) return 0;

    size_t count = tint_elf_sym_count(gnu, sysv);
    for (size_t i = 1; i < count; i++) {
        const ElfW(Sym) *s = &symtab[i];
        if (s->st_shndx == SHN_UNDEF || !s->st_size) continue;
        unsigned type = (unsigned)(s->st_info & 0xfu);
        if (type != STT_OBJECT && type != STT_NOTYPE) continue;
        uintptr_t at;
        if (s->st_shndx == SHN_ABS) at = (uintptr_t)s->st_value;
        else if (s->st_value) at = (uintptr_t)info->dlpi_addr + (uintptr_t)s->st_value;
        else continue;
        if (at != target) continue;
        q->size = (size_t)s->st_size;
        return 1;
    }
    return 0;
}

/* Byte size of the defined data symbol starting exactly at `addr`, or 0 if unavailable. */
static size_t tint_elf_addr_size(const void *addr) {
    if (!addr) return 0;
    tint_elf_query q = { addr, 0 };
    dl_iterate_phdr(tint_elf_find_cb, &q);
    return q.size;
}

#endif /* EVAN_ZUBOV_HUD_TINT_ELF_H */
