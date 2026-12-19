#!/usr/bin/env python3
import os
from pathlib import Path
import re
import subprocess
import tempfile

board = Path(__file__).resolve().parents[2]
repo = board.parents[2]
read_source = (repo / "system/basic/sys/rootfs/sdfsd.c").read_text()
write_source = (repo / "system/basic/libc/libewoksys/ewoksys/src/vfs.c").read_text()
read = re.search(r"static int sdext_read_inner\(.*?^\}", read_source, re.M | re.S)
write = re.search(r"int vfs_write\(int fd,.*?^\}", write_source, re.M | re.S)
assert read and write
harness = r'''
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <errno.h>
#include <fcntl.h>
#include <sys/types.h>
typedef struct { int unused; } vdevice_t;
typedef struct { uint64_t size; } EXT3_INODE;
typedef struct { void *read_blocks_phys; } ext3_t;
typedef struct { EXT3_INODE inode; } inode_cache_t;
typedef struct { uint64_t data, node; unsigned type; int mount_pid; struct {uint64_t size;} stat; } fsinfo_t;
typedef struct { fsinfo_t info; int flags; } fsfile_t;
#define FS_TYPE_DIR 1
#define FS_TYPE_FILE 2
#define FS_IS_TYPE(t,k) ((t)==(k))
#define VFS_UPDATE_DATA 1
#define VFS_ERR_RETRY (-2)
static EXT3_INODE disk_inode;
static inode_cache_t cached_inode;
static bool cache_hit, inode_error, _boot_mode;
static int locks, reads, direct_reads, physical_reads;
static off_t last_file_size;
static fsfile_t file;
static bool no_file, backing_changed;
static int publications, updates, writes, write_result;
static off_t position;
static uint64_t published_size;
static void fs_rdlock(void) { assert(!locks); locks++; }
static void fs_unlock(void) { assert(locks==1); locks--; }
static inode_cache_t *inode_cache_find_by_node(uint64_t node) { assert(node==7); return cache_hit ? &cached_inode : NULL; }
static int ext3_node_by_ino(ext3_t *e,int ino,EXT3_INODE *n) { (void)e; assert(ino==9); if(inode_error) return -1; *n=disk_inode; return 0; }
static uint64_t ext3_inode_file_size(const EXT3_INODE *n) { return n->size; }
static int ext3_read(ext3_t *e,EXT3_INODE *n,void *buf,int size,off_t off) { (void)e;(void)n;(void)off; assert(locks==1); memset(buf,0x5a,size); reads++;direct_reads++; return size; }
static int ext3_read_phys(ext3_t *e,EXT3_INODE *n,void *buf,uint64_t phy,int size,off_t off) { assert(phy==0x10000); physical_reads++; return ext3_read(e,n,buf,size,off); }
static int ra_read(ext3_t *e,EXT3_INODE *n,int ino,void *buf,int size,off_t off,off_t fsize) { assert(ino==9 && (uint64_t)fsize==n->size);last_file_size=fsize;return ext3_read(e,n,buf,size,off); }
static fsfile_t *vfs_get_file(int fd) { assert(fd==3);return no_file ? NULL : &file; }
static int vfs_get_by_node(uint64_t node,fsinfo_t *info) { assert(node==7);*info=file.info;return 0; }
static off_t vfs_tell(int fd) { assert(fd==3);return position; }
static int dev_write(int pid,int fd,fsinfo_t *info,off_t off,const void *buf,uint32_t size) { (void)pid;(void)buf;assert(fd==3 && size==24);writes++;if(write_result>0){if((uint64_t)off+write_result>info->stat.size)info->stat.size=off+write_result;if(backing_changed)info->data++;}return write_result; }
static void vfs_update_file(fsinfo_t *info) { updates++;file.info=*info; }
static int vfs_set_info(fsinfo_t *info,int kind) { assert(kind==VFS_UPDATE_DATA);publications++;published_size=info->stat.size;return 0; }
static int vfs_seek(int fd,off_t off) { assert(fd==3);position=off;return 0; }
#include "functions.c"
static void reset(void) { locks=reads=direct_reads=physical_reads=publications=updates=writes=0;position=0;cache_hit=inode_error=_boot_mode=no_file=backing_changed=false;disk_inode.size=cached_inode.inode.size=24;file=(fsfile_t){0};file.info=(fsinfo_t){.data=9,.node=7,.type=FS_TYPE_FILE};write_result=24; }
int main(void) {
    uint8_t data[64]; ext3_t fs={0}; fsinfo_t info;
    reset();info=file.info;
    assert(sdext_read_inner(NULL,3,1,&info,data,0,64,0,&fs)==24 && data[23]==0x5a && !locks && last_file_size==24);
    reset();cache_hit=true;info=file.info;info.stat.size=999;
    assert(sdext_read_inner(NULL,3,1,&info,data,0,64,10,&fs)==14 && !locks);
    reset();info=file.info;info.stat.size=999;
    assert(sdext_read_inner(NULL,3,1,&info,data,0,64,24,&fs)==0 && !reads && !locks);
    reset();disk_inode.size=0;info=file.info;info.stat.size=24;
    assert(sdext_read_inner(NULL,3,1,&info,data,0,64,0,&fs)==0 && !reads && !locks);
    reset();disk_inode.size=(1ULL<<32)+24;info=file.info;
    assert(sdext_read_inner(NULL,3,1,&info,data,0,64,(off_t)(1ULL<<32),&fs)==24 && (uint64_t)last_file_size==(1ULL<<32)+24);
    reset();_boot_mode=true;info=file.info;
    assert(sdext_read_inner(NULL,3,1,&info,data,0,64,0,&fs)==24 && direct_reads==1);
    reset();info=file.info;fs.read_blocks_phys=&fs;
    assert(sdext_read_inner(NULL,3,1,&info,data,0x10000,64,0,&fs)==24 && physical_reads==1);
    reset();inode_error=true;info=file.info;
    assert(sdext_read_inner(NULL,3,1,&info,data,0,64,0,&fs)==-1 && !locks);
    reset();info=file.info;
    assert(vfs_write(3,&info,data,24)==24 && publications==1 && published_size==24 && position==24);
    reset();file.info.stat.size=100;info=file.info;
    assert(vfs_write(3,&info,data,24)==24 && !publications && position==24);
    reset();file.info.stat.size=100;backing_changed=true;info=file.info;
    assert(vfs_write(3,&info,data,24)==24 && publications==1);
    reset();file.flags=O_APPEND;file.info.stat.size=100;info=file.info;
    assert(vfs_write(3,&info,data,24)==24 && publications==1 && published_size==124 && position==124);
    reset();no_file=true;info=file.info;
    assert(vfs_write(3,&info,data,24)==24 && publications==1);
    reset();info=file.info;info.type=FS_TYPE_DIR;
    assert(vfs_write(3,&info,data,24)==-1 && !writes);
    reset();write_result=VFS_ERR_RETRY;info=file.info;
    assert(vfs_write(3,&info,data,24)==-1 && errno==EAGAIN && !publications);
    puts("PASS: authoritative inode EOF/cache/64-bit/physical read and cross-process size publication (host simulation)");
    return 0;
}
'''
with tempfile.TemporaryDirectory(prefix="ewokos-rootfs-visible-") as directory:
    root = Path(directory)
    (root / "functions.c").write_text(read.group() + "\n" + write.group())
    (root / "test.c").write_text(harness)
    binary = root / "test"
    subprocess.run([os.environ.get("CC", "clang"), "-std=c99", "-O2", "-g", "-Wall", "-Wextra",
                    "-Wno-unused-parameter", "-fsanitize=address,undefined", "-I", str(root),
                    str(root / "test.c"), "-o", str(binary)], check=True)
    subprocess.run([str(binary)], check=True, timeout=30)
