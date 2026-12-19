//
// W25Q64JV (8MB / 64Mbit 四线 SPI NOR Flash) 驱动实现
// 平台: STM32H723VGTx + OCTOSPI1 (OCTOSPIM Port1, 四线, CubeMX 已初始化)
//
// 设计要点:
//   1. 只做命令/时序封装, 初始化(引脚/时钟/OCTOSPI1)由 CubeMX 的 MX_OCTOSPI1_Init 完成
//   2. 所有阻塞操作都有超时, 超时后 Abort 让 OSPI 回到 READY, 避免卡死
//   3. 写使能后回读 WEL 位确认, 防止静默失败
//   4. 编程/擦除后轮询 BUSY, 再回读校验
//
// 注意: W25Q64 是"写 1->0, 擦除 0->1", 写之前必须先擦除对应区域!
//
// Created by zhaol on 2026/12/12.
//

#include "bsp_flash.h"
#include "octospi.h"
#include "Usart/Serial.h"
#include <string.h>

/* ================= 内部状态 ================= */
static int s_err = W25Q_E_NONE;

static void W25Q_SetErr(int e)
{
    s_err = e;
}

int W25Q_GetLastError(void)
{
    return s_err;
}

const char *W25Q_ErrStr(int err)
{
    switch (err)
    {
    case W25Q_E_NONE:      return "OK";
    case W25Q_E_PARAM:     return "param";
    case W25Q_E_CMD:       return "cmd";
    case W25Q_E_TIMEOUT:   return "timeout";
    case W25Q_E_ID:        return "id";
    case W25Q_E_VERIFY:    return "verify";
    case W25Q_E_NOT_READY: return "not-ready";
    default:               return "unknown";
    }
}

/* ================= 内部: 组装 OSPI 常规命令 ================= */
/*
 *  instr     : 命令字
 *  has_addr  : 是否发 24bit 地址
 *  addr      : 地址
 *  nbdata    : 数据长度(0 = 无数据, 如 WREN/ERASE)
 *  data_mode : HAL_OSPI_DATA_NONE / _1_LINE / _4_LINES
 *  dummy     : dummy 周期数(0xEB 四线读=6, 0x4B UID=32)
 */
static void W25Q_BuildCmd(OSPI_RegularCmdTypeDef *c, uint8_t instr, uint8_t has_addr,
                          uint32_t addr, uint32_t nbdata, uint32_t data_mode, uint32_t dummy)
{
    memset(c, 0, sizeof(*c));

    c->OperationType      = HAL_OSPI_OPTYPE_COMMON_CFG;   /* 间接/自动轮询模式 */
    c->FlashId            = HAL_OSPI_FLASH_ID_1;
    c->Instruction        = instr;
    c->InstructionMode    = HAL_OSPI_INSTRUCTION_1_LINE;  /* 命令永远单线 */
    c->InstructionSize    = HAL_OSPI_INSTRUCTION_8_BITS;
    c->Address            = addr;
    c->AddressMode        = (has_addr != 0u) ? HAL_OSPI_ADDRESS_1_LINE
                                             : HAL_OSPI_ADDRESS_NONE;
    c->AddressSize        = HAL_OSPI_ADDRESS_24_BITS;
    c->AlternateBytesMode = HAL_OSPI_ALTERNATE_BYTES_NONE;
    c->DataMode           = data_mode;
    c->NbData             = nbdata;
    c->DummyCycles        = dummy;
    /* 其余字段 memset 为 0 = DTR 关闭 / DQS 关闭 / 每条命令重发指令, 均为期望值 */
}

/* 只发命令, 不带数据 (WREN / ERASE / RESET / POWERDOWN) */
static int W25Q_CmdOnly(uint8_t instr, uint8_t has_addr, uint32_t addr)
{
    OSPI_RegularCmdTypeDef c;

    W25Q_BuildCmd(&c, instr, has_addr, addr, 0u, HAL_OSPI_DATA_NONE, 0u);
    if (HAL_OSPI_Command(&hospi1, &c, W25Q_TO_CMD) != HAL_OK)
    {
        W25Q_SetErr(W25Q_E_CMD);
        return W25Q_ERR;
    }
    return W25Q_OK;
}

/* 发命令 + 读 nbdata 字节 */
static int W25Q_CmdRead(uint8_t instr, uint8_t has_addr, uint32_t addr,
                        uint8_t *buf, uint32_t nbdata, uint32_t data_mode, uint32_t dummy)
{
    OSPI_RegularCmdTypeDef c;

    W25Q_BuildCmd(&c, instr, has_addr, addr, nbdata, data_mode, dummy);
    if (HAL_OSPI_Command(&hospi1, &c, W25Q_TO_CMD) != HAL_OK)
    {
        W25Q_SetErr(W25Q_E_CMD);
        return W25Q_ERR;
    }
    if (HAL_OSPI_Receive(&hospi1, buf, W25Q_TO_CMD) != HAL_OK)
    {
        W25Q_SetErr(W25Q_E_CMD);
        return W25Q_ERR;
    }
    return W25Q_OK;
}

/* ================= 状态 / 基础 ================= */
uint8_t W25Q_ReadSR1(void)
{
    uint8_t sr = 0xFFu;

    if (W25Q_CmdRead(W25Q_CMD_READ_SR1, 0u, 0u, &sr, 1u, HAL_OSPI_DATA_1_LINE, 0u) != W25Q_OK)
    {
        return 0xFFu;
    }
    return sr;
}

uint8_t W25Q_ReadSR2(void)
{
    uint8_t sr = 0xFFu;

    if (W25Q_CmdRead(W25Q_CMD_READ_SR2, 0u, 0u, &sr, 1u, HAL_OSPI_DATA_1_LINE, 0u) != W25Q_OK)
    {
        return 0xFFu;
    }
    return sr;
}

int W25Q_WaitReady(uint32_t timeout_ms)
{
    uint32_t t0 = HAL_GetTick();

    for (;;)
    {
        if ((W25Q_ReadSR1() & W25Q_SR1_BUSY) == 0u)
        {
            return W25Q_OK;
        }
        if ((HAL_GetTick() - t0) > timeout_ms)
        {
            (void)HAL_OSPI_Abort(&hospi1);     /* 让 OSPI 回到 READY */
            W25Q_SetErr(W25Q_E_TIMEOUT);
            return W25Q_ERR;
        }
    }
}

int W25Q_WriteEnable(void)
{
    if (W25Q_CmdOnly(W25Q_CMD_WRITE_ENABLE, 0u, 0u) != W25Q_OK)
    {
        return W25Q_ERR;
    }
    if ((W25Q_ReadSR1() & W25Q_SR1_WEL) == 0u)
    {
        W25Q_SetErr(W25Q_E_NOT_READY);         /* WEL 没置起来, 写保护或命令失败 */
        return W25Q_ERR;
    }
    return W25Q_OK;
}

int W25Q_ReadID(uint8_t id[3])
{
    if (id == NULL)
    {
        W25Q_SetErr(W25Q_E_PARAM);
        return W25Q_ERR;
    }
    return W25Q_CmdRead(W25Q_CMD_JEDEC_ID, 0u, 0u, id, 3u, HAL_OSPI_DATA_1_LINE, 0u);
}

int W25Q_ReadUID(uint8_t uid[8])
{
    if (uid == NULL)
    {
        W25Q_SetErr(W25Q_E_PARAM);
        return W25Q_ERR;
    }
    /* 0x4B: 4 个 dummy 字节(32 时钟) + 64bit UID */
    return W25Q_CmdRead(W25Q_CMD_READ_UID, 0u, 0u, uid, 8u, HAL_OSPI_DATA_1_LINE, 32u);
}

int W25Q_Reset(void)
{
    if (W25Q_CmdOnly(W25Q_CMD_ENABLE_RESET, 0u, 0u) != W25Q_OK) return W25Q_ERR;
    if (W25Q_CmdOnly(W25Q_CMD_RESET_DEVICE, 0u, 0u) != W25Q_OK) return W25Q_ERR;
    HAL_Delay(2u);                              /* tRST 典型 30us, 留余量 */
    return W25Q_OK;
}

int W25Q_EnsureQuadMode(void)
{
    uint8_t sr1, sr2, buf[2];

    sr2 = W25Q_ReadSR2();
    if ((sr2 & W25Q_SR2_QE) != 0u) return W25Q_OK;   /* 已开 */

    if (W25Q_WriteEnable() != W25Q_OK) return W25Q_ERR;

    sr1 = (uint8_t)(W25Q_ReadSR1() & ~W25Q_SR1_WEL);  /* WEL 只读, 清掉避免干扰 */
    buf[0] = sr1;
    buf[1] = (uint8_t)(sr2 | W25Q_SR2_QE);

    {
        OSPI_RegularCmdTypeDef c;
        W25Q_BuildCmd(&c, W25Q_CMD_WRITE_SR, 0u, 0u, 2u, HAL_OSPI_DATA_1_LINE, 0u);
        if (HAL_OSPI_Command(&hospi1, &c, W25Q_TO_CMD) != HAL_OK)
        {
            W25Q_SetErr(W25Q_E_CMD);
            return W25Q_ERR;
        }
        if (HAL_OSPI_Transmit(&hospi1, buf, W25Q_TO_CMD) != HAL_OK)
        {
            W25Q_SetErr(W25Q_E_CMD);
            return W25Q_ERR;
        }
    }
    if (W25Q_WaitReady(W25Q_TO_PAGE) != W25Q_OK) return W25Q_ERR;

    sr2 = W25Q_ReadSR2();
    return ((sr2 & W25Q_SR2_QE) != 0u) ? W25Q_OK : W25Q_ERR;
}

int W25Q_Init(void)
{
    uint8_t id[3];

    W25Q_SetErr(W25Q_E_NONE);
    HAL_Delay(2u);                            /* 上电稳定 */

    (void)W25Q_Reset();                       /* 软复位, 失败不致命 */
    HAL_Delay(2u);

    if (W25Q_ReadID(id) != W25Q_OK)     return W25Q_ERR;
    if (id[0] != 0xEFu)                 { W25Q_SetErr(W25Q_E_ID); return W25Q_ERR; }
    if (W25Q_WaitReady(W25Q_TO_SECTOR) != W25Q_OK) return W25Q_ERR;

    (void)W25Q_EnsureQuadMode();              /* QE 未开则补上(失败不影响单线读写) */
    return W25Q_OK;
}

/* ================= 擦除 ================= */
int W25Q_EraseSector(uint32_t addr)
{
    if (addr >= W25Q_FLASH_SIZE)          { W25Q_SetErr(W25Q_E_PARAM); return W25Q_ERR; }
    if ((addr % W25Q_SECTOR_SIZE) != 0u)  { W25Q_SetErr(W25Q_E_PARAM); return W25Q_ERR; }

    if (W25Q_WriteEnable() != W25Q_OK) return W25Q_ERR;
    if (W25Q_CmdOnly(W25Q_CMD_SECTOR_ERASE, 1u, addr) != W25Q_OK) return W25Q_ERR;
    return W25Q_WaitReady(W25Q_TO_SECTOR);
}

int W25Q_EraseBlock64K(uint32_t addr)
{
    if (addr >= W25Q_FLASH_SIZE)          { W25Q_SetErr(W25Q_E_PARAM); return W25Q_ERR; }
    if ((addr % W25Q_BLOCK_SIZE) != 0u)   { W25Q_SetErr(W25Q_E_PARAM); return W25Q_ERR; }

    if (W25Q_WriteEnable() != W25Q_OK) return W25Q_ERR;
    if (W25Q_CmdOnly(W25Q_CMD_BLOCK_ERASE_64K, 1u, addr) != W25Q_OK) return W25Q_ERR;
    return W25Q_WaitReady(W25Q_TO_BLOCK);
}

int W25Q_EraseRange(uint32_t addr, uint32_t len)
{
    uint32_t end;

    if (len == 0u) return W25Q_OK;
    if ((addr + len) > W25Q_FLASH_SIZE) { W25Q_SetErr(W25Q_E_PARAM); return W25Q_ERR; }

    addr &= ~(uint32_t)(W25Q_SECTOR_SIZE - 1u);   /* 向下对齐到 4KB */
    end   = addr + len;

    while (addr < end)
    {
        if (W25Q_EraseSector(addr) != W25Q_OK) return W25Q_ERR;
        addr += W25Q_SECTOR_SIZE;
    }
    return W25Q_OK;
}

int W25Q_EraseChip(void)
{
    if (W25Q_WriteEnable() != W25Q_OK) return W25Q_ERR;
    if (W25Q_CmdOnly(W25Q_CMD_CHIP_ERASE, 0u, 0u) != W25Q_OK) return W25Q_ERR;
    return W25Q_WaitReady(W25Q_TO_CHIP);
}

/* ================= 写 ================= */
int W25Q_PageProgram(uint32_t addr, const uint8_t *buf, uint16_t len)
{
    OSPI_RegularCmdTypeDef c;

    if (buf == NULL || len == 0u || len > W25Q_PAGE_SIZE) { W25Q_SetErr(W25Q_E_PARAM); return W25Q_ERR; }
    if ((addr + len) > W25Q_FLASH_SIZE)                   { W25Q_SetErr(W25Q_E_PARAM); return W25Q_ERR; }

    if (W25Q_WriteEnable() != W25Q_OK) return W25Q_ERR;

    W25Q_BuildCmd(&c, W25Q_CMD_PAGE_PROGRAM, 1u, addr, len, HAL_OSPI_DATA_1_LINE, 0u);
    if (HAL_OSPI_Command(&hospi1, &c, W25Q_TO_CMD) != HAL_OK)
    {
        W25Q_SetErr(W25Q_E_CMD);
        return W25Q_ERR;
    }
    if (HAL_OSPI_Transmit(&hospi1, (uint8_t *)buf, W25Q_TO_CMD) != HAL_OK)
    {
        W25Q_SetErr(W25Q_E_CMD);
        return W25Q_ERR;
    }
    return W25Q_WaitReady(W25Q_TO_PAGE);
}

int W25Q_Write(uint32_t addr, const uint8_t *buf, uint32_t len)
{
    uint32_t space;
    uint16_t n;

    if (buf == NULL || len == 0u)       { W25Q_SetErr(W25Q_E_PARAM); return W25Q_ERR; }
    if ((addr + len) > W25Q_FLASH_SIZE) { W25Q_SetErr(W25Q_E_PARAM); return W25Q_ERR; }

    while (len > 0u)
    {
        space = W25Q_PAGE_SIZE - (addr % W25Q_PAGE_SIZE);   /* 本页还能写多少 */
        n     = (uint16_t)((len < space) ? len : space);

        if (W25Q_PageProgram(addr, buf, n) != W25Q_OK) return W25Q_ERR;

        addr += n;
        buf  += n;
        len  -= n;
    }
    return W25Q_OK;
}

int W25Q_WriteVerify(uint32_t addr, const uint8_t *buf, uint32_t len)
{
    uint8_t chunk[64];
    uint32_t n;

    if (W25Q_Write(addr, buf, len) != W25Q_OK) return W25Q_ERR;

    while (len > 0u)
    {
        n = (len > sizeof(chunk)) ? (uint32_t)sizeof(chunk) : len;
        if (W25Q_Read(addr, chunk, n) != W25Q_OK) return W25Q_ERR;
        if (memcmp(chunk, buf, n) != 0)
        {
            W25Q_SetErr(W25Q_E_VERIFY);
            return W25Q_ERR;
        }
        addr += n;
        buf  += n;
        len  -= n;
    }
    return W25Q_OK;
}

/* ================= 读 ================= */
int W25Q_Read(uint32_t addr, uint8_t *buf, uint32_t len)
{
    if (buf == NULL || len == 0u)       { W25Q_SetErr(W25Q_E_PARAM); return W25Q_ERR; }
    if ((addr + len) > W25Q_FLASH_SIZE) { W25Q_SetErr(W25Q_E_PARAM); return W25Q_ERR; }

    return W25Q_CmdRead(W25Q_CMD_READ_DATA, 1u, addr, buf, len, HAL_OSPI_DATA_1_LINE, 0u);
}

int W25Q_ReadDMA(uint32_t addr, uint8_t *buf, uint32_t len)
{
    OSPI_RegularCmdTypeDef c;
    uint32_t t0;

    if (buf == NULL || len == 0u)       { W25Q_SetErr(W25Q_E_PARAM); return W25Q_ERR; }
    if ((addr + len) > W25Q_FLASH_SIZE) { W25Q_SetErr(W25Q_E_PARAM); return W25Q_ERR; }

    /* ReadDMA 依赖 CubeMX 中 OCTOSPI1 的 MDMA 配置; 未配置时退回阻塞读, 避免空指针 */
    if (hospi1.hmdma == NULL)
    {
        return W25Q_Read(addr, buf, len);
    }

    W25Q_BuildCmd(&c, W25Q_CMD_READ_DATA, 1u, addr, len, HAL_OSPI_DATA_1_LINE, 0u);
    if (HAL_OSPI_Command(&hospi1, &c, W25Q_TO_CMD) != HAL_OK)
    {
        W25Q_SetErr(W25Q_E_CMD);
        return W25Q_ERR;
    }
    if (HAL_OSPI_Receive_DMA(&hospi1, buf) != HAL_OK)
    {
        W25Q_SetErr(W25Q_E_CMD);
        return W25Q_ERR;
    }

    t0 = HAL_GetTick();
    while (HAL_OSPI_GetState(&hospi1) != HAL_OSPI_STATE_READY)
    {
        if ((HAL_GetTick() - t0) > W25Q_TO_CMD)
        {
            (void)HAL_OSPI_Abort(&hospi1);
            W25Q_SetErr(W25Q_E_TIMEOUT);
            return W25Q_ERR;
        }
    }
    return W25Q_OK;
}

int W25Q_IsBlank(uint32_t addr, uint32_t len)
{
    uint8_t chunk[64];
    uint32_t n, i;

    if (len == 0u)                      return W25Q_BLANK;
    if ((addr + len) > W25Q_FLASH_SIZE) { W25Q_SetErr(W25Q_E_PARAM); return W25Q_IO_ERR; }

    while (len > 0u)
    {
        n = (len > sizeof(chunk)) ? (uint32_t)sizeof(chunk) : len;
        if (W25Q_Read(addr, chunk, n) != W25Q_OK) return W25Q_IO_ERR;

        for (i = 0u; i < n; i++)
        {
            if (chunk[i] != 0xFFu) return W25Q_NOT_BLANK;
        }
        addr += n;
        len  -= n;
    }
    return W25Q_BLANK;
}

/* ================= 内存映射 (只读) ================= */
int W25Q_MemoryMapped(void)
{
    OSPI_RegularCmdTypeDef   c;
    OSPI_MemoryMappedTypeDef mm;

    /* 0xEB: Fast Read Quad I/O, 24bit 地址 + 6 dummy + 4 线数据 */
    W25Q_BuildCmd(&c, W25Q_CMD_FAST_READ_QUAD, 1u, 0u, 0u, HAL_OSPI_DATA_4_LINES, 6u);
    if (HAL_OSPI_Command(&hospi1, &c, W25Q_TO_CMD) != HAL_OK)
    {
        W25Q_SetErr(W25Q_E_CMD);
        return W25Q_ERR;
    }

    memset(&mm, 0, sizeof(mm));
    mm.TimeOutActivation = HAL_OSPI_TIMEOUT_COUNTER_DISABLE;
    mm.TimeOutPeriod     = 0u;

    if (HAL_OSPI_MemoryMapped(&hospi1, &mm) != HAL_OK)
    {
        W25Q_SetErr(W25Q_E_CMD);
        return W25Q_ERR;
    }
    return W25Q_OK;
}

int W25Q_ExitMemoryMapped(void)
{
    if (HAL_OSPI_Abort(&hospi1) != HAL_OK)
    {
        W25Q_SetErr(W25Q_E_CMD);
        return W25Q_ERR;
    }
    return W25Q_OK;
}

uint8_t *W25Q_MapPtr(uint32_t addr)
{
    if (addr >= W25Q_FLASH_SIZE) return NULL;
    return (uint8_t *)(W25Q_MM_BASE + addr);
}

int W25Q_ReadMap(uint32_t addr, void *buf, uint32_t len)
{
    if (buf == NULL || len == 0u)       { W25Q_SetErr(W25Q_E_PARAM); return W25Q_ERR; }
    if ((addr + len) > W25Q_FLASH_SIZE) { W25Q_SetErr(W25Q_E_PARAM); return W25Q_ERR; }

    memcpy(buf, (const void *)(W25Q_MM_BASE + addr), len);
    return W25Q_OK;
}

/* ================= 低功耗 ================= */
int W25Q_Sleep(void)
{
    return W25Q_CmdOnly(W25Q_CMD_POWER_DOWN, 0u, 0u);
}

int W25Q_Wakeup(void)
{
    if (W25Q_CmdOnly(W25Q_CMD_RELEASE_PD, 0u, 0u) != W25Q_OK) return W25Q_ERR;
    HAL_Delay(1u);                              /* tRES1 典型 3us, 留余量 */
    return W25Q_OK;
}

/* ================= 调试 ================= */
int W25Q_DebugDump(void)
{
    uint8_t id[3] = {0};
    uint8_t uid[8] = {0};
    int ret = W25Q_OK;

    if (W25Q_ReadID(id) != W25Q_OK)
    {
        SERIAL_printf("[W25Q] read id FAILED, err=%s\r\n", W25Q_ErrStr(W25Q_GetLastError()));
        return W25Q_ERR;
    }

    SERIAL_printf("[W25Q] ID = %02X %02X %02X %s\r\n", id[0], id[1], id[2],
                  (id[0] == 0xEFu && id[1] == 0x40u && id[2] == 0x17u) ? "(W25Q64JV OK)" : "(mismatch!)");
    SERIAL_printf("[W25Q] SR1=0x%02X SR2=0x%02X\r\n", W25Q_ReadSR1(), W25Q_ReadSR2());

    if (W25Q_ReadUID(uid) == W25Q_OK)
    {
        SERIAL_printf("[W25Q] UID = %02X%02X%02X%02X%02X%02X%02X%02X\r\n",
                      uid[0], uid[1], uid[2], uid[3], uid[4], uid[5], uid[6], uid[7]);
    }
    else
    {
        ret = W25Q_ERR;
    }
    return ret;
}
