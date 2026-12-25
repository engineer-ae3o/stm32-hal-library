#ifndef I2S_H_
#define I2S_H_


#ifdef __cplusplus
extern "C" {
#endif


#include "stm32f411xe.h"
#include "drivers/gpio.h"
#include "drivers/dma.h"
#include "utils/board.h"
#include "utils/clock.h"
#include "utils/err.h"

#include <stdint.h>


typedef SPI_TypeDef I2S_TypeDef;

#define I2S1 ((I2S_TypeDef*)(SPI1))
#define I2S2 ((I2S_TypeDef*)(SPI2))
#define I2S3 ((I2S_TypeDef*)(SPI3))
#define I2S4 ((I2S_TypeDef*)(SPI4))
#define I2S5 ((I2S_TypeDef*)(SPI5))

typedef enum : uint8_t {
    I2S_MODE_PHILIPS         = 0b00,
    I2S_MODE_LEFT_JUSTIFIED  = 0b01,
    I2S_MODE_RIGHT_JUSTIFIED = 0b10,
} i2s_mode_t;

typedef enum : uint8_t {
    I2S_DATA_16_BITS_FRAME_16_BITS =
        (0b00U << SPI_I2SCFGR_DATLEN_Pos) |
        (0b0U << SPI_I2SCFGR_CHLEN_Pos), // DATLEN = 0b00, CHLEN = 0b0
    I2S_DATA_16_BITS_FRAME_32_BITS =
        (0b00U << SPI_I2SCFGR_DATLEN_Pos) |
        (0b1U << SPI_I2SCFGR_CHLEN_Pos), // DATLEN = 0b00, CHLEN = 0b1
    I2S_DATA_24_BITS_FRAME_32_BITS =
        (0b01U << SPI_I2SCFGR_DATLEN_Pos) |
        (0b1U << SPI_I2SCFGR_CHLEN_Pos), // DATLEN = 0b01, CHLEN = 0b1
    I2S_DATA_32_BITS_FRAME_32_BITS =
        (0b10U << SPI_I2SCFGR_DATLEN_Pos) |
        (0b1U << SPI_I2SCFGR_CHLEN_Pos), // DATLEN = 0b10, CHLEN = 0b1
} i2s_frame_t;

typedef enum : uint8_t {
    I2S_MASTER_TRANSMIT = 0b10,
    I2S_MASTER_RECEIVE  = 0b11,
} i2s_dir_t;

typedef enum : uint32_t {
    I2S_FREQ_8kHz  = 8'000,
    I2S_FREQ_16kHz = 16'000,
    I2S_FREQ_22kHz = 22'050,
    I2S_FREQ_32kHz = 32'000,
    I2S_FREQ_44kHz = 44'100,
    I2S_FREQ_48kHz = 48'000,
    I2S_FREQ_96kHz = 96'000,
} i2s_freq_t;

typedef struct {
    i2s_dir_t     direction;
    i2s_mode_t    mode;
    i2s_freq_t    frequency;
    i2s_frame_t   frame;
    audio_clock_t audio_clock;

    bool ckpol;
    bool use_mck;

    board_pin_t ws_pin;
    board_pin_t sd_pin;
    board_pin_t mclk_pin;
    board_pin_t sclk_pin;
} i2s_master_config_t;


// General API
hal_err_t i2sx_clk_enable(I2S_TypeDef* handle, bool enable);
hal_err_t i2s_master_init(I2S_TypeDef*               handle,
                          const i2s_master_config_t* config);
hal_err_t i2s_master_deinit(I2S_TypeDef* handle);
hal_err_t i2s_master_dma_init(I2S_TypeDef* handle, dma_priority_t priority);
hal_err_t i2s_master_dma_deinit(I2S_TypeDef* handle);

// DMA backed oneshot transfers API.
hal_err_t i2s_master_transmit_oneshot(I2S_TypeDef*  handle,
                                      const void*   data,
                                      uint16_t      size,
                                      dma_done_cb_t callback,
                                      void*         arg);
hal_err_t i2s_master_receive_oneshot(I2S_TypeDef*  handle,
                                     void*         data,
                                     uint16_t      size,
                                     dma_done_cb_t callback,
                                     void*         arg);

// Double buffering API.
// NOTE: These APIs are mutually exclusive with the DMA oneshot functions
// NOTE: Only data reception is supported. Determine which buffer is free with i2s_master_dbm_get_filled_buffer()
hal_err_t i2s_master_dbm_init(I2S_TypeDef*  handle,
                              void*         buf_0,
                              void*         buf_1,
                              uint16_t      size,
                              dma_done_cb_t callback,
                              void*         arg);
hal_err_t i2s_master_dbm_deinit(I2S_TypeDef* handle);

// When start is called, the DMA starts filling buffer A, and then the isr is fired on completion, then starts filling B
// i2s_master_dbm_stop(...) can be used to pause the transaction, and i2s_master_dbm_start(...) to resume or start.
hal_err_t i2s_master_dbm_start(I2S_TypeDef* handle);
hal_err_t i2s_master_dbm_stop(I2S_TypeDef* handle);

// Returns 0 (out parameter) if the first buffer is filled and the DMA controller has started filling the second buffer
// Returns 1 (out parameter) if the second buffer is filled and the DMA controller has started filling the first buffer again
hal_err_t i2s_master_dbm_get_filled_buffer(I2S_TypeDef* handle,
                                           uint8_t*     buffer_idx);


#ifdef __cplusplus
}
#endif


#endif // I2S_H_
