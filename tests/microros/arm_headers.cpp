// Compile with the real MCU/FreeRTOS include paths to check port compatibility.
#include "mid_callback_byte_stream.hpp"
#include "mid_buffered_byte_stream.hpp"
#include "mid_framed_byte_stream.hpp"
#include "mid_microros_worker.hpp"

void checkMicroROSHeaders()
{
    MicroROSWorker worker;
    (void)worker.attach();
    (void)worker.invoke([] { return true; }, true);
    worker.processOne(0);
    CallbackByteStream callback({});
    BufferedByteStream buffered({});
    FramedByteStream framed({});
    (void)callback.init();
    (void)buffered.open();
    (void)framed.init();
}
