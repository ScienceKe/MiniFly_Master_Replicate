#ifndef __FLIP_H
#define __FLIP_H

#include <stdint.h>
#include <stdbool.h>

/* 翻滚功能已裁剪为占位接口，保证链接符号存在 */
void setFlipDir(uint8_t dir);
extern bool isExitFlip;

#endif /* __FLIP_H */
