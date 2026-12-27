#ifndef HUD_TEST_LINK_H
#define HUD_TEST_LINK_H

#include <elf.h>
#include <stddef.h>
#include <stdint.h>

struct dl_phdr_info {
    uintptr_t dlpi_addr;
    const char *dlpi_name;
    const Elf64_Phdr *dlpi_phdr;
    Elf64_Half dlpi_phnum;
};

int dl_iterate_phdr(int (*cb)(struct dl_phdr_info *, size_t, void *), void *data);

#endif
