// DFPlayer Mini driver — send-only, one wire.
//
// The module listens on a plain 9600-baud serial line. Every instruction is
// exactly 10 bytes:
//
//   0x7E 0xFF 0x06 CMD 0x00 PARAM_HI PARAM_LO CHK_HI CHK_LO 0xEF
//   |    |    |    |   |                      |             |
//   |    |    |    |   feedback (0 = don't    checksum      end byte
//   |    |    |    |   bother replying)
//   |    |    |    which instruction
//   |    |    how many bytes follow (always 6)
//   |    version
//   start byte
//
// The checksum is the negative of the sum of the six middle bytes. If it is
// wrong the module silently ignores the packet — which is the usual reason a
// hand-built DFPlayer command "does nothing".

#include "driver/uart.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "dfplayer.h"

#define DF_UART    UART_NUM_1 // UART0 is the console (D6/D7) — do not touch it
#define DF_TX_GPIO 2          // D1 on the XIAO. D6/D7 are the console, D2-D5 are servos.
#define DF_BAUD    9600       // fixed by the DFPlayer, not a choice

// Instruction codes from the DFPlayer datasheet
#define DF_CMD_NEXT        0x01
#define DF_CMD_PREV        0x02
#define DF_CMD_PLAY_TRACK  0x03
#define DF_CMD_SET_VOLUME  0x06
#define DF_CMD_SELECT_DEV  0x09
#define DF_CMD_RESET       0x0C
#define DF_CMD_PLAY_FOLDER 0x0F
#define DF_CMD_STOP        0x16
#define DF_CMD_LOOP_FOLDER 0x17

#define DF_DEV_SDCARD      0x02

#define DF_BOOT_MS         2000 // module ignores everything for ~1.5-2 s after power-up
#define DF_GAP_MS          40   // it also needs a breather between packets

static const char *TAG = "dfplayer";
static bool df_ready = false; // false until the UART is actually installed

static void df_send(uint8_t cmd, uint8_t param_hi, uint8_t param_lo)
{
    if (!df_ready)
    {
        return; // UART never came up — do nothing rather than crash
    }

    uint8_t p[10];
    p[0] = 0x7E;
    p[1] = 0xFF;
    p[2] = 0x06;
    p[3] = cmd;
    p[4] = 0x00; // no feedback wanted (our TX-only wiring can't receive it anyway)
    p[5] = param_hi;
    p[6] = param_lo;

    uint16_t sum = (uint16_t)p[1] + p[2] + p[3] + p[4] + p[5] + p[6];
    uint16_t chk = (uint16_t)(0u - sum); // two's complement negative
    p[7] = (uint8_t)(chk >> 8);
    p[8] = (uint8_t)(chk & 0xFF);
    p[9] = 0xEF;

    uart_write_bytes(DF_UART, (const char *)p, sizeof(p));
    vTaskDelay(pdMS_TO_TICKS(DF_GAP_MS));
}

void dfplayer_set_volume(uint8_t vol)
{
    if (vol > 30)
    {
        vol = 30;
    }
    df_send(DF_CMD_SET_VOLUME, 0x00, vol);
}

void dfplayer_play(uint8_t folder, uint8_t track)
{
    // 0x0F takes the folder in the high byte and the track in the low byte,
    // so (1, 3) means /01/003.mp3
    df_send(DF_CMD_PLAY_FOLDER, folder, track);
}

void dfplayer_play_track(uint16_t n)
{
    df_send(DF_CMD_PLAY_TRACK, (uint8_t)(n >> 8), (uint8_t)(n & 0xFF));
}

void dfplayer_loop_folder(uint8_t folder)
{
    df_send(DF_CMD_LOOP_FOLDER, 0x00, folder);
}

void dfplayer_next(void)
{
    df_send(DF_CMD_NEXT, 0x00, 0x00);
}

void dfplayer_prev(void)
{
    df_send(DF_CMD_PREV, 0x00, 0x00);
}

void dfplayer_stop(void)
{
    df_send(DF_CMD_STOP, 0x00, 0x00);
}

// The module ignores commands for ~2 s after power-up. Rather than freezing
// app_main() for that long, we wait inside a throwaway task that deletes
// itself once the module has been told which storage to use.
static void df_late_init_task(void *arg)
{
    vTaskDelay(pdMS_TO_TICKS(DF_BOOT_MS));

    df_send(DF_CMD_SELECT_DEV, 0x00, DF_DEV_SDCARD);
    dfplayer_set_volume(18); // moderate: loud audio makes the mic deaf to "Hi Jolly"

    ESP_LOGI(TAG, "ready (SD card selected, volume 18/30)");
    vTaskDelete(NULL);
}

void dfplayer_init(void)
{
    const uart_config_t cfg = {
        .baud_rate = DF_BAUD,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };

    // Small buffers: we only ever write 10 bytes at a time and never read.
    esp_err_t err = uart_driver_install(DF_UART, 256, 256, 0, NULL, 0);
    if (err != ESP_OK)
    {
        ESP_LOGE(TAG, "uart_driver_install failed: %s — no sound this boot",
                 esp_err_to_name(err));
        return;
    }
    err = uart_param_config(DF_UART, &cfg);
    if (err != ESP_OK)
    {
        ESP_LOGE(TAG, "uart_param_config failed: %s", esp_err_to_name(err));
        return;
    }
    // Only TX is wired. UART_PIN_NO_CHANGE means "leave that pin alone".
    err = uart_set_pin(DF_UART, DF_TX_GPIO, UART_PIN_NO_CHANGE,
                       UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
    if (err != ESP_OK)
    {
        ESP_LOGE(TAG, "uart_set_pin failed: %s", esp_err_to_name(err));
        return;
    }

    df_ready = true;
    ESP_LOGI(TAG, "UART1 up on GPIO%d (D1), waiting %d ms for the module",
             DF_TX_GPIO, DF_BOOT_MS);

    xTaskCreate(df_late_init_task, "df_init", 2048, NULL, 3, NULL);
}
