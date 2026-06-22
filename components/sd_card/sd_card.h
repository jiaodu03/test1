#ifndef __SD_CARD_H
#define __SD_CARD_H

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

// 全局状态标志（外部任务可访问）
extern bool g_is_printing;        // 是否正在执行打印/雕刻任务
extern volatile bool g_is_uploading;  // 是否正在上传文件
extern volatile bool gcode_task_running;  // GCode解析任务是否运行中

// 文件信息结构体
// 用于OLED界面显示文件列表（文件名、大小、起始簇）
typedef struct {
    char name[13];       // 文件名（8.3格式，如 TEST.NC）
    uint32_t size;       // 文件大小（字节）
    uint32_t start_cluster;  // 文件的起始簇号（FAT32用）
} file_info_t;

/**
 * @brief SD卡操作状态枚举
 */
typedef enum {
    SD_OK = 0,           // 操作成功
    SD_ERROR,            // 通用错误
    SD_TIMEOUT,          // 通信超时
    SD_NO_CARD,          // 未检测到SD卡
    SD_INVALID_PARTITION // 无效分区（无法识别文件系统）
} SD_Status_t;

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief 初始化SD卡底层硬件（SPI总线 + SD卡基础协议）
 * @return SD卡状态码
 */
SD_Status_t sd_init(void);

/**
 * @brief 从SD卡读取一个扇区（固定512字节）
 * @param block_addr 块号（扇区地址）
 * @param buf 数据接收缓冲区
 * @return 状态码
 */
SD_Status_t sd_read_block(uint32_t block_addr, uint8_t *buf);

/**
 * @brief 向SD卡写入一个扇区（固定512字节）
 * @param block_addr 块号
 * @param buf 要写入的数据缓冲区
 * @return 状态码
 */
SD_Status_t sd_write_block(uint32_t block_addr, uint8_t *buf);

/**
 * @brief 初始化FAT32文件系统
 *        自动识别MBR分区/无MBR格式
 * @return 状态码
 */
SD_Status_t fat_init(void);

/**
 * @brief 读取整个文件（简易接口）
 * @param filename 文件名（支持 8.3 格式）
 * @param buf 读取数据存放缓冲区
 * @param buf_len 缓冲区最大长度
 * @return 实际读取字节数，0=失败
 */
uint32_t fat_read_file(const char *filename, uint8_t *buf, uint32_t buf_len);

/**
 * @brief 从文件指定偏移位置读取数据（支持大文件分段读取）
 * @param filename 文件名
 * @param buf 数据缓冲区
 * @param len 要读取的长度
 * @param offset 相对于文件开头的偏移字节
 * @return 实际读取字节数，0=失败或读完
 */
uint32_t fat_read_file_offset(const char *filename, uint8_t *buf, uint32_t len, uint32_t offset);

/**
 * @brief 写入文件（支持覆盖/追加）
 * @param filename 文件名
 * @param data 要写入的数据
 * @param len 数据长度
 * @param append true=追加写 false=覆盖写
 * @return 实际写入字节数，0=失败
 */
uint32_t fat_write_file(const char *filename, uint8_t *data, size_t len, bool append);

/**
 * @brief 关闭文件写入，结束写入流程并更新FAT表/目录项
 */
void fat_close_write(void);

/**
 * @brief 反初始化SD卡，释放SPI总线与资源
 */
void sd_deinit(void);

/**
 * @brief 调试用：打印根目录所有文件信息
 */
void fat_debug_dump_root(void);

/**
 * @brief 删除指定文件
 * @param filename 文件名
 * @return 状态码
 */
SD_Status_t fat_delete_file(const char *filename);

/**
 * @brief 获取根目录文件列表
 * @param files 存储文件列表的结构体数组
 * @param max_files 最多读取多少个文件
 * @return 实际获取到的文件数量
 */
uint32_t fat_list_files(file_info_t *files, uint32_t max_files);

#ifdef __cplusplus
}
#endif

#endif