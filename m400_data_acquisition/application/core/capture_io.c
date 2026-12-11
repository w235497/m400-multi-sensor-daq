#include "capture_io.h"
#include <errno.h>

int daq_file_write(FILE *fp, const void *data, size_t size,
                   DaqEventModule module, DaqEventCode code)
{
    errno = 0;
    if (!fp || (!data && size)) {
        daq_event_error(module, code, EINVAL);
        return -1;
    }
    off_t before = ftello(fp);
    errno = 0;
    size_t actual = fwrite(data, 1, size, fp);
    if (actual != size) {
        daq_event_io_error(module, code, errno ? (unsigned)errno : EIO,
                          before < 0 ? UINT64_MAX : (uint64_t)before, size, actual);
        return -1;
    }
    return 0;
}

int daq_file_flush(FILE *fp, DaqEventModule module)
{
    if (!fp) return 0;
    errno = 0;
    if (fflush(fp) != 0) {
        daq_event_error(module, DAQ_E_FLUSH, errno ? (unsigned)errno : EIO);
        return -1;
    }
    /* fflush成功只表示交给底层写入，不是fsync或掉电完整性保证。 */
    return 0;
}

int daq_file_close(FILE **fp, DaqEventModule module)
{
    int result;
    if (!fp || !*fp) return 0;
    result = daq_file_flush(*fp, module);
    errno = 0;
    if (fclose(*fp) != 0) {
        daq_event_error(module, DAQ_E_CLOSE, errno ? (unsigned)errno : EIO);
        result = -1;
    }
    *fp = NULL;
    return result;
}
