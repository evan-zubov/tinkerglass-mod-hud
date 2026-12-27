// SPDX-License-Identifier: AGPL-3.0-or-later
#include <assert.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include <link.h>
#define TINT_ELF_ITERATE test_elf_iterate_phdr
static int test_elf_iterate_phdr(int (*cb)(struct dl_phdr_info *, size_t, void *), void *data);
#include "tint_elf.h"

/* One contiguous fake image split into a data PT_LOAD and an ELF metadata PT_LOAD. */
typedef struct {
    unsigned char guard[64];
    unsigned char exported_a[24];
    unsigned char exported_b[40];
    unsigned char exported_near_end[16];
    Elf64_Sym syms[6];
    Elf64_Dyn dyn[8];
    uint32_t sysv[16];
    uint32_t gnu[32];
} fake_image;

static fake_image img;
static Elf64_Phdr phdrs[3];
static int use_gnu;
static int bias_mode;  /* 0: zero bias/absolute pointers, 1: bias+relative, 2: bias+relocated */
static uintptr_t load_bias;

static int test_elf_iterate_phdr(int (*cb)(struct dl_phdr_info *, size_t, void *), void *data) {
    struct dl_phdr_info info = {
        .dlpi_addr = load_bias,
        .dlpi_name = "fake.elf",
        .dlpi_phdr = phdrs,
        .dlpi_phnum = 3,
    };
    return cb(&info, sizeof info, data);
}

static Elf64_Addr image_offset(const void *p) {
    return (Elf64_Addr)((uintptr_t)p - (uintptr_t)&img);
}

static Elf64_Addr image_ptr(const void *p) {
    return bias_mode == 1 ? image_offset(p) : (Elf64_Addr)(uintptr_t)p;
}

static Elf64_Addr sym_value(const void *p) {
    return bias_mode == 0 ? (Elf64_Addr)(uintptr_t)p : image_offset(p);
}

static void setup(void) {
    memset(&img, 0, sizeof img);
    memset(phdrs, 0, sizeof phdrs);
    load_bias = bias_mode == 0 ? 0 : (uintptr_t)&img;
    uintptr_t data_len = (uintptr_t)&img.syms - (uintptr_t)&img.guard;

    phdrs[0] = (Elf64_Phdr){
        .p_type = PT_LOAD,
        .p_flags = PF_R,
        .p_vaddr = bias_mode == 0 ? (Elf64_Addr)(uintptr_t)&img.guard : 0,
        .p_memsz = data_len,
    };
    phdrs[1] = (Elf64_Phdr){
        .p_type = PT_LOAD,
        .p_flags = PF_R,
        .p_vaddr = bias_mode == 0 ? (Elf64_Addr)(uintptr_t)&img.syms : image_offset(&img.syms),
        .p_memsz = sizeof img - data_len,
    };
    phdrs[2] = (Elf64_Phdr){
        .p_type = PT_DYNAMIC,
        .p_vaddr = bias_mode == 0 ? (Elf64_Addr)(uintptr_t)img.dyn : image_offset(img.dyn),
        .p_memsz = sizeof img.dyn,
    };

    img.syms[1] = (Elf64_Sym){
        .st_info = STT_OBJECT,
        .st_shndx = 1,
        .st_value = sym_value(img.exported_a),
        .st_size = sizeof img.exported_a,
    };
    img.syms[2] = (Elf64_Sym){
        .st_info = STT_OBJECT,
        .st_shndx = 1,
        .st_value = sym_value(img.exported_near_end),
        .st_size = sizeof img.exported_near_end + 64,
    };
    img.syms[3] = (Elf64_Sym){
        .st_info = STT_OBJECT,
        .st_shndx = 1,
        .st_value = sym_value(img.exported_b),
        .st_size = sizeof img.exported_b,
    };

    img.dyn[0] = (Elf64_Dyn){ DT_SYMTAB, { .d_ptr = image_ptr(img.syms) } };
    img.dyn[1] = (Elf64_Dyn){ DT_SYMENT, { .d_val = sizeof(Elf64_Sym) } };
    if (use_gnu) {
        /* One bucket whose chain ends at symbol 3; count = 4 symbols (0..3). */
        uint32_t *g = img.gnu;
        g[0] = 1;  /* nbuckets */
        g[1] = 1;  /* symoffset */
        g[2] = 1;  /* bloom words */
        g[3] = 6;  /* bloom shift */
        g[4] = 0; g[5] = 0; /* one 64-bit bloom word = two uint32_t */
        g[6] = 1;  /* bucket[0] = first symbol index of the only chain */
        g[7] = 0; g[8] = 0; g[9] = 1; /* chains[0..1] continue, chains[2] ends at symbol 3 (exported_b) */
        img.dyn[2] = (Elf64_Dyn){ DT_GNU_HASH, { .d_ptr = image_ptr(img.gnu) } };
    } else {
        img.sysv[0] = 1;  /* nbucket */
        img.sysv[1] = 4;  /* nchain = number of dynamic symbols */
        img.dyn[2] = (Elf64_Dyn){ DT_HASH, { .d_ptr = image_ptr(img.sysv) } };
    }
    img.dyn[3] = (Elf64_Dyn){ DT_NULL, { .d_val = 0 } };
}

static void assert_malformed_rejected(void) {
    /* Missing DT_NULL before the bounded end of PT_DYNAMIC. */
    setup();
    phdrs[2].p_memsz = 3 * sizeof(Elf64_Dyn);
    assert(tint_elf_addr_size(img.exported_a) == 0);

    /* DT_SYMTAB outside every mapped segment. */
    setup();
    img.dyn[0].d_un.d_ptr = (Elf64_Addr)(UINTPTR_MAX - 8);
    assert(tint_elf_addr_size(img.exported_a) == 0);

    /* Wrong symbol entry size. */
    setup();
    img.dyn[1].d_un.d_val = sizeof(Elf64_Sym) + 1;
    assert(tint_elf_addr_size(img.exported_a) == 0);

    /* Oversized hash table / chain index pointing outside readable memory. */
    setup();
    if (use_gnu) {
        uint32_t *g = img.gnu;
        g[6] = UINT32_MAX;
    } else {
        img.sysv[1] = UINT32_MAX;
    }
    assert(tint_elf_addr_size(img.exported_a) == 0);
}

int main(void) {
    for (bias_mode = 0; bias_mode <= 2; bias_mode++) {
        for (use_gnu = 0; use_gnu <= 1; use_gnu++) {
            setup();
            assert(tint_elf_addr_size(img.exported_a) == sizeof img.exported_a);
            assert(tint_elf_addr_size(img.exported_b) == sizeof img.exported_b);

            /* Interior address, missing symbol, unreadable range and overflowed range. */
            assert(tint_elf_addr_size(img.exported_a + 4) == 0);
            assert(tint_elf_addr_size(img.guard) == 0);
            assert(tint_elf_addr_size(img.exported_near_end) == 0);
            img.syms[1].st_size = SIZE_MAX;
            assert(tint_elf_addr_size(img.exported_a) == 0);
            img.syms[1].st_size = sizeof img.exported_a;

            /* Drop PF_R only on the data segment; ELF metadata stays readable. */
            phdrs[0].p_flags = 2;  /* PF_W without PF_R */
            assert(tint_elf_addr_size(img.exported_a) == 0);
            phdrs[0].p_flags = PF_R;
            assert(tint_elf_addr_size(NULL) == 0);

            assert_malformed_rejected();
        }
    }
    puts("tint_elf_test: PASS");
    return 0;
}
