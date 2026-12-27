#ifndef HUD_TEST_ELF_H
#define HUD_TEST_ELF_H

#include <stdint.h>

typedef uint64_t Elf64_Addr;
typedef uint64_t Elf64_Off;
typedef uint16_t Elf64_Half;
typedef uint32_t Elf64_Word;
typedef int32_t Elf64_Sword;
typedef uint64_t Elf64_Xword;

typedef struct {
    Elf64_Word st_name;
    unsigned char st_info, st_other;
    Elf64_Half st_shndx;
    Elf64_Addr st_value;
    Elf64_Xword st_size;
} Elf64_Sym;

typedef struct {
    Elf64_Xword d_tag;
    union {
        Elf64_Xword d_val;
        Elf64_Addr d_ptr;
    } d_un;
} Elf64_Dyn;

typedef struct {
    Elf64_Word p_type, p_flags;
    Elf64_Off p_offset;
    Elf64_Addr p_vaddr, p_paddr, p_filesz, p_memsz, p_align;
} Elf64_Phdr;

#define ElfW(t) Elf64_##t

#define PT_LOAD 1
#define PT_DYNAMIC 2
#define PF_R 4
#define DT_NULL 0
#define DT_HASH 4
#define DT_SYMTAB 6
#define DT_SYMENT 11
#define DT_GNU_HASH 0x6ffffef5
#define SHN_UNDEF 0
#define SHN_ABS 0xfff1
#define STT_NOTYPE 0
#define STT_OBJECT 1

#endif
