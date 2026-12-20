/*
  © [2025] Microchip Technology Inc. and its subsidiaries.

    Subject to your compliance with these terms, you may use Microchip 
    software and any derivatives exclusively with Microchip products. 
    You are responsible for complying with 3rd party license terms  
    applicable to your use of 3rd party software (including open source  
    software) that may accompany Microchip software. SOFTWARE IS "AS IS." 
    NO WARRANTIES, WHETHER EXPRESS, IMPLIED OR STATUTORY, APPLY TO THIS 
    SOFTWARE, INCLUDING ANY IMPLIED WARRANTIES OF NON-INFRINGEMENT,  
    MERCHANTABILITY, OR FITNESS FOR A PARTICULAR PURPOSE. IN NO EVENT 
    WILL MICROCHIP BE LIABLE FOR ANY INDIRECT, SPECIAL, PUNITIVE, 
    INCIDENTAL OR CONSEQUENTIAL LOSS, DAMAGE, COST OR EXPENSE OF ANY 
    KIND WHATSOEVER RELATED TO THE SOFTWARE, HOWEVER CAUSED, EVEN IF 
    MICROCHIP HAS BEEN ADVISED OF THE POSSIBILITY OR THE DAMAGES ARE 
    FORESEEABLE. TO THE FULLEST EXTENT ALLOWED BY LAW, MICROCHIP'S 
    TOTAL LIABILITY ON ALL CLAIMS RELATED TO THE SOFTWARE WILL NOT 
    EXCEED AMOUNT OF FEES, IF ANY, YOU PAID DIRECTLY TO MICROCHIP FOR 
    THIS SOFTWARE.
*/
#include "modbus.h"
#include "usart.h"
/*
   This example application sets up an RTU server and handles modbus requests

   While the nanoModbus stack is compatible with all function codes, this server 
   implementation specifically supports the following function codes:
   
   FC 01 (0x01) Read Coils
   FC 02 (0x02) Read Discrete Inputs
   FC 03 (0x03) Read Holding Registers
   FC 04 (0x04) Read Input Registers
   FC 05 (0x05) Write Single Coil
   FC 06 (0x06) Write Single Register
   FC 15 (0x0F) Write Multiple Coils
   FC 16 (0x10) Write Multiple Registers
*/

nmbs_platform_conf platform_conf;
nmbs_callbacks callbacks;
nmbs_t nmbs;

volatile circular_buffer modbus_usart_rx_cb;
// A single nmbs_bitfield variable can keep 2000 coils
nmbs_bitfield server_coils = {0};
uint16_t server_registers[REGS_ADDR_MAX + 1] = {0};

// Read-only data: discrete inputs and input registers
nmbs_bitfield server_discrete_inputs = {0};
uint16_t server_input_registers[INPUT_REGS_ADDR_MAX + 1] = {0};

// Circular buffer for UART RX
#define RX_BUFFER_SIZE 256
static uint8_t rx_buffer[RX_BUFFER_SIZE];
static volatile uint16_t rx_head = 0;
static volatile uint16_t rx_tail = 0;

uint8_t  rx_byte;

int32_t read_serial(uint8_t* buf, uint16_t count, int32_t byte_timeout_ms, void* arg);
int32_t write_serial(const uint8_t* buf, uint16_t count, int32_t byte_timeout_ms, void* arg);

extern volatile int32_t milliseconds;


void onError(void) {
    // Trap here
    while(1);

}


nmbs_error handle_read_coils(uint16_t address, uint16_t quantity, nmbs_bitfield coils_out, uint8_t unit_id, void* arg) {
    if (address + quantity > COILS_ADDR_MAX + 1)
        return NMBS_EXCEPTION_ILLEGAL_DATA_ADDRESS;

    // Read our coils values into coils_out
    for (int i = 0; i < quantity; i++) {
        bool value = nmbs_bitfield_read(server_coils, address + i);
        nmbs_bitfield_write(coils_out, i, value);
    }

    return NMBS_ERROR_NONE;
}


nmbs_error handle_write_multiple_coils(uint16_t address, uint16_t quantity, const nmbs_bitfield coils, uint8_t unit_id,
                                       void* arg) {
    if (address + quantity > COILS_ADDR_MAX + 1)
        return NMBS_EXCEPTION_ILLEGAL_DATA_ADDRESS;

    // Write coils values to our server_coils
    for (int i = 0; i < quantity; i++) {
        nmbs_bitfield_write(server_coils, address + i, nmbs_bitfield_read(coils, i));
    }

    return NMBS_ERROR_NONE;
}

nmbs_error handle_write_single_coil(uint16_t address, bool value, uint8_t unit_id, void* arg) {
    if (address > COILS_ADDR_MAX + 1)
        return NMBS_EXCEPTION_ILLEGAL_DATA_ADDRESS;

    // Write coils values to our server_coils
        nmbs_bitfield_write(server_coils, address, value);

    return NMBS_ERROR_NONE;
}

nmbs_error handle_read_discrete_inputs(uint16_t address, uint16_t quantity, nmbs_bitfield inputs_out, uint8_t unit_id,
                                        void* arg) {
    if (address + quantity > DISCRETE_INPUTS_ADDR_MAX + 1)
        return NMBS_EXCEPTION_ILLEGAL_DATA_ADDRESS;

    // Read our discrete input values into inputs_out
    for (int i = 0; i < quantity; i++) {
        bool value = nmbs_bitfield_read(server_discrete_inputs, address + i);
        nmbs_bitfield_write(inputs_out, i, value);
    }

    return NMBS_ERROR_NONE;
}


nmbs_error handle_read_holding_registers(uint16_t address, uint16_t quantity, uint16_t* registers_out, uint8_t unit_id,
                                          void* arg) {
    if (address + quantity > REGS_ADDR_MAX + 1)
        return NMBS_EXCEPTION_ILLEGAL_DATA_ADDRESS;

    // Read our registers values into registers_out
    for (int i = 0; i < quantity; i++)
        registers_out[i] = server_registers[address + i];

    return NMBS_ERROR_NONE;
}


nmbs_error handle_read_input_registers(uint16_t address, uint16_t quantity, uint16_t* registers_out, uint8_t unit_id,
                                        void* arg) {
    if (address + quantity > INPUT_REGS_ADDR_MAX + 1)
        return NMBS_EXCEPTION_ILLEGAL_DATA_ADDRESS;

    // Read our input registers values into registers_out
    for (int i = 0; i < quantity; i++)
        registers_out[i] = server_input_registers[address + i];

    return NMBS_ERROR_NONE;
}


nmbs_error handle_write_multiple_registers(uint16_t address, uint16_t quantity, const uint16_t* registers,
                                           uint8_t unit_id, void* arg) {
    if (address + quantity > REGS_ADDR_MAX + 1)
        return NMBS_EXCEPTION_ILLEGAL_DATA_ADDRESS;

    // Write registers values to our server_registers
    for (int i = 0; i < quantity; i++)
        server_registers[address + i] = registers[i];

    return NMBS_ERROR_NONE;
}

nmbs_error handle_write_single_register(uint16_t address, uint16_t value, uint8_t unit_id, void* arg){
    
    if (address > REGS_ADDR_MAX + 1)
        return NMBS_EXCEPTION_ILLEGAL_DATA_ADDRESS;

    // Write registers values to our server_registers
    server_registers[address] = value;

    return NMBS_ERROR_NONE;
    
}

void NMBS_init(void){
    
    HAL_UART_Receive_IT(&huart1, &rx_byte, 1);
    nmbs_platform_conf_create(&platform_conf);
    platform_conf.transport = NMBS_TRANSPORT_RTU;
    platform_conf.read = read_serial;
    platform_conf.write = write_serial;
    platform_conf.arg = NULL;

    
    nmbs_callbacks_create(&callbacks);
    callbacks.read_coils = handle_read_coils;
    callbacks.read_discrete_inputs = handle_read_discrete_inputs;
    callbacks.write_multiple_coils = handle_write_multiple_coils;
    callbacks.write_single_coil = handle_write_single_coil;
    callbacks.read_holding_registers = handle_read_holding_registers;
    callbacks.read_input_registers = handle_read_input_registers;
    callbacks.write_multiple_registers = handle_write_multiple_registers;
    callbacks.write_single_register = handle_write_single_register;

    // Create the modbus server
    
    nmbs_error err = nmbs_server_create(&nmbs, RTU_SERVER_ADDRESS, &platform_conf, &callbacks);
    if (err != NMBS_ERROR_NONE) {
        onError();
    }

    nmbs_set_read_timeout(&nmbs, 10);
    nmbs_set_byte_timeout(&nmbs, 5);
    
    
}

void NMBS_tasks(void) {
    
    nmbs_error err;

        err = nmbs_server_poll(&nmbs);
        // This will probably never happen, since we don't return < 0 in our platform funcs
        if (err == NMBS_ERROR_TRANSPORT){
            onError();
        }
              
}

 
//*****************************************************************************
int32_t read_serial(uint8_t* buf, uint16_t count, int32_t byte_timeout_ms, void* arg)
{
    (void)arg;
    uint16_t n = 0;
    uint32_t t0 = HAL_GetTick();
    while (n < count) {
        if (rx_head != rx_tail) {
            buf[n++] = rx_buffer[rx_tail];
            rx_tail = (uint16_t)((rx_tail + 1u) % RX_BUFFER_SIZE);
            t0 = HAL_GetTick();
        } else if (byte_timeout_ms >= 0 && (HAL_GetTick() - t0) > (uint32_t)byte_timeout_ms) {
            break;
        }
    }
    return n;

    
}

//---------------------------------------------------------------------------

// UART-based write function
//
// Parameters:
//   buf             - pointer to the buffer containing data to send
//   count           - number of bytes to write
//   byte_timeout_ms - timeout in milliseconds to wait to send each byte:
//                       if > 0, wait that many ms per byte;
//                       if 0, one non-blocking attempt;
//                       if < 0, wait indefinitely.
//   arg             - a pointer to the UART handle (or can be unused if you hardwire UART1)
// Returns:
//   The number of bytes actually written. A value less than "count" indicates that a
//   per?byte timeout occurred. A negative return value indicates a transport error.

int32_t write_serial(const uint8_t* buf, uint16_t count, int32_t byte_timeout_ms, void* arg)
{
	(void)arg; 
    HAL_StatusTypeDef status = HAL_UART_Transmit(&huart1, (uint8_t*)buf, count, byte_timeout_ms > 0 ? byte_timeout_ms * count : HAL_MAX_DELAY);
	rx_tail = rx_head; /* throw away echo if RE doesn't turn off during transmission */
    return (status == HAL_OK) ? (int32_t)count : 0;
}

/* UART RX interrupt callback */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart) {
    if (huart->Instance == USART1) 
    {
        uint16_t next_head = (rx_head + 1) % RX_BUFFER_SIZE;
        if (next_head != rx_tail) {
            rx_buffer[rx_head] = rx_byte;
            rx_head = next_head;
        }
	    HAL_UART_Receive_IT(&huart1, &rx_byte, 1);  // recieve again
    }
}

