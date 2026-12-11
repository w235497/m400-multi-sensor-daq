#ifndef CORE_CAPTURE_IO_H
#define CORE_CAPTURE_IO_H

#include "capture_events.h"
#include <stdio.h>
#include <stddef.h>

/* 只写原来的字节，不改变文件格式。短写即失败，登记实际errno或EIO。
 * 调用方失败后必须停止该文件后续写入，不能假装丢失部分不存在。 */
int daq_file_write(FILE *fp, const void *data, size_t size,
                   DaqEventModule module, DaqEventCode code);
int daq_file_flush(FILE *fp, DaqEventModule module);
/* 由文件所有者在线程join成功后关闭；置NULL避免重复使用已关闭的流。 */
int daq_file_close(FILE **fp, DaqEventModule module);

#endif
