#include "include/uart.h"

#include <string.h>

#include "dmx/hal/include/timer.h"
#include "dmx/include/service.h"
#include "driver/uart.h"
#include "endian.h"
#include "rdm/include/driver.h"
#include "rdm/include/uid.h"

#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 0, 0)
#include "esp_private/esp_clk.h"
#include "esp_private/periph_ctrl.h"
#include "esp_timer.h"
#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 2, 0)
#include "soc/uart_periph.h"
#endif
#else
#include "driver/periph_ctrl.h"
#include "driver/timer.h"
#endif

#define DMX_UART_FULL_DEFAULT 1
#define DMX_UART_EMPTY_DEFAULT 8

static struct dmx_uart_t {
  const int num;
  uart_dev_t *const dev;
  intr_handle_t isr_handle;
} dmx_uart_context[DMX_NUM_MAX] = {
    {.num = 0, .dev = UART_LL_GET_HW(0)},
    {.num = 1, .dev = UART_LL_GET_HW(1)},
#if SOC_UART_NUM > 2
    {.num = 2, .dev = UART_LL_GET_HW(2)},
#endif
};

enum {
  RDM_TYPE_IS_NOT_RDM = 0,  // The packet is not RDM.
  RDM_TYPE_IS_DISCOVERY,    // The packet is an RDM discovery request.
  RDM_TYPE_IS_RESPONSE,     // The packet is an RDM response.
  RDM_TYPE_IS_BROADCAST,    // The packet is a non-discovery RDM broadcast.
  RDM_TYPE_IS_REQUEST,      // The packet is a standard RDM request.
  RDM_TYPE_IS_UNKNOWN,  // The packet is RDM, but it is unclear what type it is.
};

void DMX_ISR_ATTR dmx_uart_rx_frame_end(void *arg, int drop, int err,
                                        int *task_awoken) {
  dmx_driver_t *const driver = arg;
  const dmx_port_t dmx_num = driver->dmx_num;

  taskENTER_CRITICAL_ISR(DMX_SPINLOCK(dmx_num));
  if (driver->dmx.progress != DMX_PROGRESS_IN_DATA) {
    // Already closed (e.g. by the other ISR) - nothing to do
    taskEXIT_CRITICAL_ISR(DMX_SPINLOCK(dmx_num));
    return;
  }

  int size = driver->dmx.head - drop;
  if (size < 0) {
    size = 0;
  } else if (size > DMX_PACKET_SIZE_MAX) {
    size = DMX_PACKET_SIZE_MAX;
  }

  // An empty frame (break followed by another break) is not worth reporting
  if (size == 0 && err == DMX_OK) {
    driver->dmx.progress = DMX_PROGRESS_STALE;
    driver->dmx.status = DMX_STATUS_IDLE;
    dmx_timer_stop(dmx_num);
    taskEXIT_CRITICAL_ISR(DMX_SPINLOCK(dmx_num));
    return;
  }

  // Stop the timer before a task may use it to send a response
  dmx_timer_stop(dmx_num);

  // Publish the frame to the task-side buffer
  memcpy(driver->dmx.data, driver->dmx.rx, size);
  driver->dmx.frame.size = size;
  driver->dmx.frame.sc = size > 0 ? driver->dmx.rx[0] : -1;
  driver->dmx.frame.err = err;
  driver->dmx.frame.ready = true;
  driver->dmx.progress = DMX_PROGRESS_COMPLETE;
  driver->dmx.status = DMX_STATUS_IDLE;
  if (driver->task_waiting) {
    xTaskNotifyFromISR(driver->task_waiting, err, eSetValueWithOverwrite,
                       task_awoken);
  }
  taskEXIT_CRITICAL_ISR(DMX_SPINLOCK(dmx_num));
}

static void DMX_ISR_ATTR dmx_uart_isr(void *arg) {
  const int64_t now = dmx_timer_get_micros_since_boot();
  dmx_driver_t *const driver = arg;
  const dmx_port_t dmx_num = driver->dmx_num;
  int task_awoken = false;

  while (true) {
    const uint32_t intr_flags = dmx_uart_get_interrupt_status(dmx_num);
    if (intr_flags == 0) break;

    // DMX Receive ####################################################
    if (intr_flags & DMX_INTR_RX_ALL) {
      uint8_t *const rx = driver->dmx.rx;

      // A frame is "open" from the break until it is closed by one of: the
      // requested slot count being reached, the next break, the line going
      // idle (hardware timer), a UART error, or a complete RDM packet.
      taskENTER_CRITICAL_ISR(DMX_SPINLOCK(dmx_num));
      int dmx_head = driver->dmx.head;
      // The progress describes the outgoing packet when the driver is sending
      const int progress = driver->dmx.status == DMX_STATUS_SENDING
                               ? DMX_PROGRESS_STALE
                               : driver->dmx.progress;
      const bool frame_open = (progress == DMX_PROGRESS_IN_BREAK ||
                               progress == DMX_PROGRESS_IN_MAB ||
                               progress == DMX_PROGRESS_IN_DATA);

      // Drain the FIFO into the receive buffer while a frame is open. Bytes
      // received before the first break, after a closed frame or beyond the
      // buffer are discarded.
      const int fifo_len = dmx_uart_get_rxfifo_len(dmx_num);
      int read_len = 0;
      if (frame_open && dmx_head >= 0 && dmx_head < DMX_PACKET_SIZE_MAX) {
        read_len = DMX_PACKET_SIZE_MAX - dmx_head;
        dmx_uart_read_rxfifo(dmx_num, &rx[dmx_head], &read_len);
        dmx_head += read_len;
        driver->dmx.head = dmx_head;
      }
      if (read_len > 0 && !(intr_flags & DMX_INTR_RX_BREAK)) {
        // UART ISR cannot detect MAB so we go straight to DMX_PROGRESS_IN_DATA
        driver->dmx.progress = DMX_PROGRESS_IN_DATA;
        driver->dmx.last_slot_timestamp = now;
        if (dmx_head == read_len && !driver->is_controller) {
          // These are the first slots so start the line idle detection
          dmx_timer_set_alarm_from_now(dmx_num, DMX_RX_IDLE_TIMEOUT_US);
          dmx_timer_start(dmx_num);
        }
      }
      taskEXIT_CRITICAL_ISR(DMX_SPINLOCK(dmx_num));
      const int discarded = fifo_len - read_len;
      if (discarded > 0) {
        dmx_uart_rxfifo_reset(dmx_num);
      }
      // Don't clear an interrupt that was raised after reading the status
      dmx_uart_clear_interrupt(dmx_num, intr_flags & DMX_INTR_RX_ALL);

      // Handle DMX break condition
      if (intr_flags & DMX_INTR_RX_BREAK) {
        if (progress == DMX_PROGRESS_IN_DATA) {
          // The frame in progress ends here and is valid whatever its length
          // (E1.11 allows 1 to 512 data slots). The break itself is pushed to
          // the FIFO as a null slot. It may have been read in an earlier pass
          // and does not belong to the frame. If bytes were discarded in this
          // pass, the null slot is among them.
          const int drop = discarded > 0 ? 0 : 1;
          dmx_uart_rx_frame_end(driver, drop, DMX_OK, &task_awoken);
        }

        // Open a new frame unless a task is using the driver to send
        taskENTER_CRITICAL_ISR(DMX_SPINLOCK(dmx_num));
        if (!driver->dmx.send_pending &&
            driver->dmx.status != DMX_STATUS_SENDING) {
          driver->dmx.status = DMX_STATUS_RECEIVING;
          driver->dmx.progress = DMX_PROGRESS_IN_BREAK;
          driver->dmx.head = 0;
        }
        taskEXIT_CRITICAL_ISR(DMX_SPINLOCK(dmx_num));
        continue;  // Nothing else to do on DMX break
      }

      // Nothing to do unless a frame is being received
      if (!frame_open || (progress != DMX_PROGRESS_IN_DATA && read_len == 0)) {
        continue;
      }

      // A null slot without stop bits is the beginning of a break, not an error
      const bool is_break = !(intr_flags & DMX_INTR_RX_FIFO_OVERFLOW) &&
                            dmx_head > 0 && rx[dmx_head - 1] == 0;

      // A UART error closes the frame immediately with an error
      if ((intr_flags & DMX_INTR_RX_ERR) && !is_break) {
        const int err = intr_flags & DMX_INTR_RX_FIFO_OVERFLOW
                            ? DMX_ERR_UART_OVERFLOW   // UART overflow
                            : DMX_ERR_IMPROPER_SLOT;  // Missing stop bits
        dmx_uart_rx_frame_end(driver, 0, err, &task_awoken);
        continue;
      }

      if (read_len == 0) {
        continue;  // No new slot for the frame in progress
      }

      // Determine the type of the packet that was received
      int rdm_type;
      const uint8_t sc = rx[0];  // DMX start-code.
      if (sc == RDM_SC) {
        rdm_type = RDM_TYPE_IS_UNKNOWN;  // Determine actual type later
      } else if (sc == RDM_PREAMBLE || sc == RDM_DELIMITER) {
        rdm_type = RDM_TYPE_IS_DISCOVERY;
      } else {
        rdm_type = RDM_TYPE_IS_NOT_RDM;
        taskENTER_CRITICAL_ISR(DMX_SPINLOCK(dmx_num));
        // Get the best resolution on the controller EOP timestamp
        driver->dmx.controller_eop_timestamp = now;
        taskEXIT_CRITICAL_ISR(DMX_SPINLOCK(dmx_num));
      }

      // Set inter-slot timer for RDM response packets
      if (driver->is_controller && rdm_type != RDM_TYPE_IS_NOT_RDM) {
        dmx_timer_set_counter(dmx_num, 0);
        dmx_timer_set_alarm(dmx_num, RDM_TIMING_RESPONDER_INTER_SLOT_MAX,
                            false);
      }

      bool packet_is_complete = false;
      while (true) {
        if (rdm_type == RDM_TYPE_IS_DISCOVERY) {
          // Parse an RDM discovery response packet
          if (dmx_head < 17) {
            packet_is_complete = false;
            break;  // Haven't received the minimum packet size
          }

          // Get the delimiter index
          int delimiter_idx = 0;
          for (; delimiter_idx <= 7; ++delimiter_idx) {
            const uint8_t slot_value = rx[delimiter_idx];
            if (slot_value != RDM_PREAMBLE) {
              if (slot_value != RDM_DELIMITER) {
                delimiter_idx = 9;  // Force invalid packet type
              }
              break;
            }
          }
          if (delimiter_idx > 8) {
            rdm_type = RDM_TYPE_IS_NOT_RDM;
            continue;  // Packet is malformed - treat it as DMX
          }

          // Process RDM discovery response packet
          if (dmx_head < delimiter_idx + 17) {
            packet_is_complete = false;
            break;  // Haven't received full RDM_PID_DISC_UNIQUE_BRANCH response
          } else if (!rdm_parse_header(rx, NULL)) {
            rdm_type = RDM_TYPE_IS_NOT_RDM;
            continue;  // Packet is malformed - treat it as DMX
          } else {
            driver->dmx.last_responder_pid = RDM_PID_DISC_UNIQUE_BRANCH;
            driver->dmx.responder_sent_last = true;
            packet_is_complete = true;
            break;
          }
        } else if (rdm_type != RDM_TYPE_IS_NOT_RDM) {
          // Parse a standard RDM packet
          uint8_t msg_len;
          if (dmx_head < sizeof(rdm_header_t) + 2) {
            packet_is_complete = false;
            break;  // Haven't received full RDM header and checksum yet
          } else if (rx[1] != RDM_SUB_SC || !rdm_cc_is_valid(rx[20]) ||
                     (msg_len = rx[2]) < sizeof(rdm_header_t)) {
            rdm_type = RDM_TYPE_IS_NOT_RDM;
            continue;  // Packet is malformed - treat it as DMX
          } else if (dmx_head < msg_len + 2) {
            packet_is_complete = false;
            break;  // Haven't received full RDM packet and checksum yet
          } else if (!rdm_parse_header(rx, NULL)) {
            rdm_type = RDM_TYPE_IS_NOT_RDM;
            continue;  // Packet is malformed - treat it as DMX
          } else {
            bool responder_sent_last;
            const rdm_cc_t cc = rx[20];
            const rdm_pid_t *pid = (rdm_pid_t *)&rx[21];
            const rdm_uid_t *uid_ptr = (rdm_uid_t *)&rx[3];
            const rdm_uid_t dest_uid = {.man_id = bswap16(uid_ptr->man_id),
                                        .dev_id = bswap32(uid_ptr->dev_id)};
            if (!rdm_cc_is_request(cc)) {
              rdm_type = RDM_TYPE_IS_RESPONSE;
              responder_sent_last = true;
            } else if (rdm_uid_is_broadcast(&dest_uid)) {
              rdm_type = RDM_TYPE_IS_BROADCAST;
              responder_sent_last = false;
            } else {
              rdm_type = RDM_TYPE_IS_REQUEST;
              responder_sent_last = false;
            }
            if (!responder_sent_last) {
              taskENTER_CRITICAL_ISR(DMX_SPINLOCK(dmx_num));
              driver->dmx.controller_eop_timestamp = now;
              driver->dmx.last_controller_pid = bswap16(*pid);
              taskEXIT_CRITICAL_ISR(DMX_SPINLOCK(dmx_num));
            } else {
              taskENTER_CRITICAL_ISR(DMX_SPINLOCK(dmx_num));
              driver->dmx.last_responder_pid = bswap16(*pid);
              taskEXIT_CRITICAL_ISR(DMX_SPINLOCK(dmx_num));
            }
            taskENTER_CRITICAL_ISR(DMX_SPINLOCK(dmx_num));
            driver->dmx.responder_sent_last = responder_sent_last;
            taskEXIT_CRITICAL_ISR(DMX_SPINLOCK(dmx_num));
            packet_is_complete = true;
            break;
          }
        } else {
          // Standard DMX packet (null or alternate start code). Its length is
          // not known in advance: the frame is closed by the next break or by
          // line idle, or right now if the buffer is full or the task only
          // asked for the first rx_size slots.
          // TODO: verify that a data collision hasn't happened
          taskENTER_CRITICAL_ISR(DMX_SPINLOCK(dmx_num));
          driver->dmx.last_controller_pid = 0;
          driver->dmx.responder_sent_last = false;
          packet_is_complete = (dmx_head >= driver->dmx.rx_size ||
                                dmx_head >= DMX_PACKET_SIZE_MAX);
          taskEXIT_CRITICAL_ISR(DMX_SPINLOCK(dmx_num));
          break;
        }
      }
      if (packet_is_complete) {
        dmx_uart_rx_frame_end(driver, 0, DMX_OK, &task_awoken);
      }
    }

    // DMX Transmit #####################################################
    else if (intr_flags & DMX_INTR_TX_DATA) {
      // Write data to the UART and clear the interrupt
      int write_len = driver->dmx.size - driver->dmx.head;
      dmx_uart_write_txfifo(dmx_num, &driver->dmx.data[driver->dmx.head],
                            &write_len);
      driver->dmx.head += write_len;
      dmx_uart_clear_interrupt(dmx_num, DMX_INTR_TX_DATA);

      // Allow FIFO to empty when done writing data
      if (driver->dmx.head == driver->dmx.size) {
        dmx_uart_disable_interrupt(dmx_num, DMX_INTR_TX_DATA);
      }
    } else if (intr_flags & DMX_INTR_TX_DONE) {
      // Disable write interrupts and clear the interrupt
      dmx_uart_disable_interrupt(dmx_num, DMX_INTR_TX_ALL);
      dmx_uart_clear_interrupt(dmx_num, DMX_INTR_TX_DONE);

      // Record the EOP timestamp if this device is the DMX controller
      if (driver->is_controller) {
        taskENTER_CRITICAL_ISR(DMX_SPINLOCK(dmx_num));
        driver->dmx.controller_eop_timestamp = now;
        taskEXIT_CRITICAL_ISR(DMX_SPINLOCK(dmx_num));
      }

      // Update the DMX status and notify task
      taskENTER_CRITICAL_ISR(DMX_SPINLOCK(dmx_num));
      driver->dmx.progress = DMX_PROGRESS_COMPLETE;
      driver->dmx.status = DMX_STATUS_IDLE;
      if (driver->task_waiting) {
        xTaskNotifyFromISR(driver->task_waiting, DMX_OK, eNoAction,
                           &task_awoken);
      }
      taskEXIT_CRITICAL_ISR(DMX_SPINLOCK(dmx_num));

      // Skip the rest of the ISR loop if an RDM response is not expected
      if (!driver->is_controller || driver->dmx.last_controller_pid == 0 ||
          (driver->dmx.last_request_was_broadcast &&
           driver->dmx.last_controller_pid != RDM_PID_DISC_UNIQUE_BRANCH)) {
        continue;
      }

      // Determine if a DMX break is expected in the response packet
      int progress;
      if (driver->dmx.last_controller_pid == RDM_PID_DISC_UNIQUE_BRANCH) {
        progress = DMX_PROGRESS_IN_DATA;
        driver->dmx.head = 0;  // Not expecting a DMX break
      } else {
        progress = DMX_PROGRESS_STALE;
        driver->dmx.head = DMX_HEAD_WAITING_FOR_BREAK;
      }

      // Flip the DMX bus so the response may be read
      taskENTER_CRITICAL_ISR(DMX_SPINLOCK(dmx_num));
      dmx_uart_rxfifo_reset(dmx_num);
      dmx_uart_set_rts(dmx_num, 1);
      driver->dmx.progress = progress;
      taskEXIT_CRITICAL_ISR(DMX_SPINLOCK(dmx_num));
    }
  }

  if (task_awoken) portYIELD_FROM_ISR();
}

bool dmx_uart_init(dmx_port_t dmx_num, void *isr_context, int isr_flags) {
  struct dmx_uart_t *uart = &dmx_uart_context[dmx_num];

  periph_module_enable(uart_periph_signal[dmx_num].module);
  if (dmx_num != 0) {  // Default UART port for console
#if SOC_UART_REQUIRE_CORE_RESET
    // ESP32C3 workaround to prevent UART outputting garbage data
    uart_ll_set_reset_core(uart->dev, true);
    periph_module_reset(uart_periph_signal[dmx_num].module);
    uart_ll_set_reset_core(uart->dev, false);
#else
    periph_module_reset(uart_periph_signal[dmx_num].module);
#endif
  }
#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 0, 0)
  uint32_t sclk_freq;
#if CONFIG_IDF_TARGET_ESP32C6
  // UART2 on C6 is a LP UART, with fixed GPIO pins for tx, rx, and rts
  if (dmx_num == 2) {
    LP_CLKRST.lpperi.lp_uart_clk_sel = 0;  // Use LP_UART_SCLK_LP_FAST
  } else {
    uart_ll_set_sclk(uart->dev, UART_SCLK_DEFAULT);
  }
  uart_get_sclk_freq(UART_SCLK_DEFAULT, &sclk_freq);
#else
  uart_ll_set_sclk(uart->dev, UART_SCLK_DEFAULT);
  uart_get_sclk_freq(UART_SCLK_DEFAULT, &sclk_freq);
#endif
  uart_ll_set_baudrate(uart->dev, DMX_BAUD_RATE, sclk_freq);
#else
  uart_ll_set_sclk(uart->dev, UART_SCLK_APB);
  uart_ll_set_baudrate(uart->dev, DMX_BAUD_RATE);
#endif
  uart_ll_set_mode(uart->dev, UART_MODE_UART);
  uart_ll_set_parity(uart->dev, UART_PARITY_DISABLE);
  uart_ll_set_data_bit_num(uart->dev, UART_DATA_8_BITS);
  uart_ll_set_stop_bits(uart->dev, UART_STOP_BITS_2);
  uart_ll_tx_break(uart->dev, 0);
  uart_ll_set_tx_idle_num(uart->dev, 0);
  uart_ll_set_hw_flow_ctrl(uart->dev, UART_HW_FLOWCTRL_DISABLE, 0);
  uart_ll_set_txfifo_empty_thr(uart->dev, DMX_UART_EMPTY_DEFAULT);
  uart_ll_set_rxfifo_full_thr(uart->dev, DMX_UART_FULL_DEFAULT);

  dmx_uart_rxfifo_reset(dmx_num);
  dmx_uart_txfifo_reset(dmx_num);
  dmx_uart_disable_interrupt(dmx_num, UART_LL_INTR_MASK);
  dmx_uart_clear_interrupt(dmx_num, UART_LL_INTR_MASK);

  esp_intr_alloc(uart_periph_signal[dmx_num].irq, isr_flags, dmx_uart_isr,
                 isr_context, &uart->isr_handle);

  return uart;
}

void dmx_uart_deinit(dmx_port_t dmx_num) {
  struct dmx_uart_t *uart = &dmx_uart_context[dmx_num];
  if (uart->num != 0) {  // Default UART port for console
    periph_module_disable(uart_periph_signal[uart->num].module);
  }
}

bool dmx_uart_set_pin(dmx_port_t dmx_num, int tx, int rx, int rts) {
  struct dmx_uart_t *uart = &dmx_uart_context[dmx_num];
  esp_err_t err = uart_set_pin(uart->num, tx, rx, rts, -1);
  return (err == ESP_OK);
}

uint32_t dmx_uart_get_baud_rate(dmx_port_t dmx_num) {
  struct dmx_uart_t *uart = &dmx_uart_context[dmx_num];
#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 0, 0)
  uint32_t sclk_freq;
  uart_get_sclk_freq(UART_SCLK_DEFAULT, &sclk_freq);
  return uart_ll_get_baudrate(uart->dev, sclk_freq);
#else
  return uart_ll_get_baudrate(uart->dev);
#endif
}

void dmx_uart_set_baud_rate(dmx_port_t dmx_num, uint32_t baud_rate) {
  struct dmx_uart_t *uart = &dmx_uart_context[dmx_num];
#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 0, 0)
  uint32_t sclk_freq;
  uart_get_sclk_freq(UART_SCLK_DEFAULT, &sclk_freq);
  uart_ll_set_baudrate(uart->dev, baud_rate, sclk_freq);
#else
  uart_ll_set_baudrate(uart->dev, baud_rate);
#endif
}

void DMX_ISR_ATTR dmx_uart_invert_tx(dmx_port_t dmx_num, int invert) {
  struct dmx_uart_t *uart = &dmx_uart_context[dmx_num];
#if CONFIG_IDF_TARGET_ESP32C6
  uart->dev->conf0_sync.txd_inv = invert;
  uart_ll_update(uart->dev);
#else
  uart->dev->conf0.txd_inv = invert;
#endif
}

int dmx_uart_get_rts(dmx_port_t dmx_num) {
  struct dmx_uart_t *uart = &dmx_uart_context[dmx_num];
#if CONFIG_IDF_TARGET_ESP32C6
  return uart->dev->conf0_sync.sw_rts;
#else
  return uart->dev->conf0.sw_rts;
#endif
}

int DMX_ISR_ATTR dmx_uart_get_interrupt_status(dmx_port_t dmx_num) {
  struct dmx_uart_t *uart = &dmx_uart_context[dmx_num];
  return uart_ll_get_intsts_mask(uart->dev);
}

void DMX_ISR_ATTR dmx_uart_enable_interrupt(dmx_port_t dmx_num, int mask) {
  struct dmx_uart_t *uart = &dmx_uart_context[dmx_num];
  uart_ll_ena_intr_mask(uart->dev, mask);
}

void DMX_ISR_ATTR dmx_uart_disable_interrupt(dmx_port_t dmx_num, int mask) {
  struct dmx_uart_t *uart = &dmx_uart_context[dmx_num];
  uart_ll_disable_intr_mask(uart->dev, mask);
}

void DMX_ISR_ATTR dmx_uart_clear_interrupt(dmx_port_t dmx_num, int mask) {
  struct dmx_uart_t *uart = &dmx_uart_context[dmx_num];
  uart_ll_clr_intsts_mask(uart->dev, mask);
}

uint32_t DMX_ISR_ATTR dmx_uart_get_rxfifo_len(dmx_port_t dmx_num) {
  struct dmx_uart_t *uart = &dmx_uart_context[dmx_num];
  return uart_ll_get_rxfifo_len(uart->dev);
}

void DMX_ISR_ATTR dmx_uart_read_rxfifo(dmx_port_t dmx_num, uint8_t *buf,
                                       int *size) {
  struct dmx_uart_t *uart = &dmx_uart_context[dmx_num];
  const int rxfifo_len = uart_ll_get_rxfifo_len(uart->dev);
  if (*size > rxfifo_len) {
    *size = rxfifo_len;
  }
  uart_ll_read_rxfifo(uart->dev, buf, *size);
}

void DMX_ISR_ATTR dmx_uart_set_rts(dmx_port_t dmx_num, int set) {
  struct dmx_uart_t *uart = &dmx_uart_context[dmx_num];
  uart_ll_set_rts_active_level(uart->dev, set);
}

void DMX_ISR_ATTR dmx_uart_rxfifo_reset(dmx_port_t dmx_num) {
  struct dmx_uart_t *uart = &dmx_uart_context[dmx_num];
  uart_ll_rxfifo_rst(uart->dev);
}

uint32_t DMX_ISR_ATTR dmx_uart_get_txfifo_len(dmx_port_t dmx_num) {
  struct dmx_uart_t *uart = &dmx_uart_context[dmx_num];
  return uart_ll_get_txfifo_len(uart->dev);
}

void DMX_ISR_ATTR dmx_uart_write_txfifo(dmx_port_t dmx_num, const void *buf,
                                        int *size) {
  struct dmx_uart_t *uart = &dmx_uart_context[dmx_num];
  const int txfifo_len = uart_ll_get_txfifo_len(uart->dev);
  if (*size > txfifo_len) *size = txfifo_len;
  uart_ll_write_txfifo(uart->dev, (uint8_t *)buf, *size);
}

void DMX_ISR_ATTR dmx_uart_txfifo_reset(dmx_port_t dmx_num) {
  struct dmx_uart_t *uart = &dmx_uart_context[dmx_num];
  uart_ll_txfifo_rst(uart->dev);
}
