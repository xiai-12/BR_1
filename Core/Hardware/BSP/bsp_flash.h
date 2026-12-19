//
// W25Q64JV (8MB / 64Mbit 四线 SPI NOR Flash) 驱动
// 平台: STM32H723VGTx + OCTOSPI1 (OCTOSPIM Port1, 四线)
// 引脚: CLK=PB2  NCS=PE11  IO0=PD11  IO1=PB0  IO2=PA3  IO3=PA1
//
// 特性:
//   - 命令级封装 (单线/四线), 不依赖外部初始化代码, 只管 W25Q64 时序
//   - 擦除 / 编程 / 读取 / 校验 / 空白检测 / 内存映射 (XIP)
//   - 写保护状态检查, 软复位, QE 位自检, 唯一 ID 读取
//   - 所有阻塞操作带超时, 超时可 Abort 恢复
//
// Created by zhaol on 2026/12/12.
//

#ifndef __BSP_FLASH_H__
#define __BSP_FLASH_H__

#include "main.h"

/* ================= 容量与结构 ================= */
#define W25Q_FLASH_SIZE          (8u * 1024u * 1024u)   /* 8MB = 64Mbit */
#define W25Q_SECTOR_SIZE         4096u                  /* 最小擦除单位 4KB */
#define W25Q_BLOCK_SIZE          65536u                 /* 大块擦除单位 64KB */
#define W25Q_PAGE_SIZE           256u                   /* 最大单次编程 256B */

/* ================= 命令字 ================= */
#define W25Q_CMD_WRITE_SR        0x01
#define W25Q_CMD_PAGE_PROGRAM    0x02
#define W25Q_CMD_READ_DATA       0x03
#define W25Q_CMD_WRITE_DISABLE   0x04
#define W25Q_CMD_READ_SR1        0x05
#define W25Q_CMD_WRITE_ENABLE    0x06
#define W25Q_CMD_FAST_READ       0x0B
#define W25Q_CMD_SECTOR_ERASE    0x20
#define W25Q_CMD_READ_SR2        0x35
#define W25Q_CMD_READ_UID        0x4B
#define W25Q_CMD_BLOCK_ERASE_32K 0x52
#define W25Q_CMD_READ_SFDP       0x5A
#define W25Q_CMD_BLOCK_ERASE_64K 0xD8
#define W25Q_CMD_FAST_READ_QUAD  0xEB
#define W25Q_CMD_CHIP_ERASE      0xC7
#define W25Q_CMD_ENABLE_RESET    0x66
#define W25Q_CMD_RESET_DEVICE    0x99
#define W25Q_CMD_JEDEC_ID        0x9F
#define W25Q_CMD_POWER_DOWN      0xB9
#define W25Q_CMD_RELEASE_PD      0xAB

/* ================= 状态寄存器位 ================= */
#define W25Q_SR1_BUSY            0x01    /* 忙 */
#define W25Q_SR1_WEL             0x02    /* 写使能锁存 */
#define W25Q_SR1_BP0             0x04    /* 块保护 */
#define W25Q_SR1_BP1             0x08
#define W25Q_SR1_BP2             0x10
#define W25Q_SR1_TB              0x20
#define W25Q_SR1_SEC             0x40
#define W25Q_SR1_SRP0            0x80
#define W25Q_SR2_QE              0x02    /* 四线使能 */

/* ================= 超时(ms) ================= */
#define W25Q_TO_PAGE             100u
#define W25Q_TO_SECTOR           2000u
#define W25Q_TO_BLOCK            5000u
#define W25Q_TO_CHIP             60000u
#define W25Q_TO_CMD              5000u

/* ================= 返回值 ================= */
#define W25Q_OK                  0
#define W25Q_ERR                 1

/* 空白检测专用 */
#define W25Q_BLANK               1
#define W25Q_NOT_BLANK           0
#define W25Q_IO_ERR             (-1)

/* 错误码 (W25Q_GetLastError) */
#define W25Q_E_NONE              0
#define W25Q_E_PARAM             1
#define W25Q_E_CMD               2
#define W25Q_E_TIMEOUT           3
#define W25Q_E_ID                4
#define W25Q_E_VERIFY            5
#define W25Q_E_NOT_READY         6

/* 内存映射基址 (OCTOSPI1) */
#define W25Q_MM_BASE             0x90000000u

/* ================= 基础 ================= */
int      W25Q_Init(void);                                  /* 复位+QE自检+ID校验 */
int      W25Q_Reset(void);                                 /* 0x66/0x99 软复位 */
int      W25Q_EnsureQuadMode(void);                        /* 确保 SR2.QE = 1 */
int      W25Q_ReadID(uint8_t id[3]);                       /* EF 40 17 */
int      W25Q_ReadUID(uint8_t uid[8]);                     /* 64bit 唯一 ID */

/* ================= 状态 ================= */
uint8_t  W25Q_ReadSR1(void);
uint8_t  W25Q_ReadSR2(void);
int      W25Q_WaitReady(uint32_t timeout_ms);
int      W25Q_WriteEnable(void);
int      W25Q_GetLastError(void);
const char *W25Q_ErrStr(int err);
int      W25Q_DebugDump(void);                             /* 串口打印 ID/SR/UID */

/* ================= 擦除 ================= */
int      W25Q_EraseSector(uint32_t addr);                  /* 4KB */
int      W25Q_EraseBlock64K(uint32_t addr);                /* 64KB */
int      W25Q_EraseRange(uint32_t addr, uint32_t len);     /* 按 4KB 扇区循环擦 */
int      W25Q_EraseChip(void);                             /* 整片 */

/* ================= 写 ================= */
int      W25Q_PageProgram(uint32_t addr, const uint8_t *buf, uint16_t len);
int      W25Q_Write(uint32_t addr, const uint8_t *buf, uint32_t len);
int      W25Q_WriteVerify(uint32_t addr, const uint8_t *buf, uint32_t len);

/* ================= 读 ================= */
int      W25Q_Read(uint32_t addr, uint8_t *buf, uint32_t len);
int      W25Q_ReadDMA(uint32_t addr, uint8_t *buf, uint32_t len);
int      W25Q_IsBlank(uint32_t addr, uint32_t len);        /* BLANK/NOT_BLANK/IO_ERR */

/* ================= 内存映射 (只读, XIP) ================= */
int      W25Q_MemoryMapped(void);
int      W25Q_ExitMemoryMapped(void);
uint8_t *W25Q_MapPtr(uint32_t addr);
int      W25Q_ReadMap(uint32_t addr, void *buf, uint32_t len);   /* 映射区 memcpy */

/* ================= 低功耗 ================= */
int      W25Q_Sleep(void);
int      W25Q_Wakeup(void);

#endif /* __BSP_FLASH_H__ */
