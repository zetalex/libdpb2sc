#ifndef __DPB2SC_H_INCLUDED__
#define __DPB2SC_H_INCLUDED__

extern "C" {
#include <stdio.h>
#include <unistd.h>
#include <stdlib.h>
#include <sys/wait.h>
#include <string.h>
#include "timer.h"
#include <semaphore.h>
#include <sys/shm.h>
#include <sys/file.h>
#include <fcntl.h>
#include <time.h>
#include <zmq.h>
#include "json-c/json.h"
#include <math.h>
#include <dirent.h>
#include <signal.h>
#include <regex.h>
#include <termios.h>
#include "uthash.h"
#include <linux/serial.h>
#include <sys/ioctl.h>
#include <sys/param.h>
#include <sys/mman.h>
#include <stdint.h>

#include <poll.h>
#include "i2c.h"
#include "linux/errno.h"
#include <COPacketCmdHkDig.h>

/* Logging and Debugging macros*/
#ifdef DAQ_MODE
#define LOG_PRINTF(...) do{ \
    sem_wait(&sem_zmq_logging); \
    char _msg_log[1024]; \
    int _len = snprintf(_msg_log, sizeof(_msg_log), __VA_ARGS__); \
    if(_len > 0) { \
        DAQ_Inter->SendLog(_msg_log,ToolFramework::LogLevel::Warning); \
        printf("INFO: %s", _msg_log); \
    }\
    sem_post(&sem_zmq_logging); \
} while(0) 

#define DEBUG_PRINTF_1(...) do{ \
    sem_wait(&sem_zmq_logging); \
    if(debug_flag >=1) { \
        char _msg_log[1024]; \
        int _len = snprintf(_msg_log, sizeof(_msg_log), __VA_ARGS__); \
        if(_len > 0) { \
            DAQ_Inter->SendLog(_msg_log,ToolFramework::LogLevel::Debug); \
            printf("DEBUG LVL 1: %s", _msg_log); \
        }\
    } \
    sem_post(&sem_zmq_logging); \
} while(0) 

#define DEBUG_PRINTF_2(...) do{ \
    sem_wait(&sem_zmq_logging); \
    if(debug_flag >=2) { \
        char _msg_log[1024]; \
        int _len = snprintf(_msg_log, sizeof(_msg_log), __VA_ARGS__); \
        if(_len > 0) { \
            DAQ_Inter->SendLog(_msg_log,ToolFramework::LogLevel::Debug1); \
            printf("DEBUG LVL 2: %s", _msg_log); \
        }\
    } \
    sem_post(&sem_zmq_logging); \
} while(0) 

#else

#define LOG_PRINTF(...) do{ \
    sem_wait(&sem_zmq_logging); \
    char _msg_log[1024]; \
    int _len = snprintf(_msg_log, sizeof(_msg_log), __VA_ARGS__); \
    if(_len > 0) { \
        zmq_send(logging_publisher,_msg_log,strlen(_msg_log),0); \
        printf("INFO: %s ",_msg_log); \
    } \
    sem_post(&sem_zmq_logging); \
} while(0) 

#define DEBUG_PRINTF_1(...) do{ \
    sem_wait(&sem_zmq_logging); \
    if(debug_flag >=1) { \
        char _msg_log[1024]; \
        int _len = snprintf(_msg_log, sizeof(_msg_log), __VA_ARGS__); \
        if(_len > 0) { \
            zmq_send(logging_publisher,_msg_log,strlen(_msg_log),0); \
            printf("DEBUG LVL 1: %s ",_msg_log); \
        } \
    } \
    sem_post(&sem_zmq_logging); \
} while(0) 

#define DEBUG_PRINTF_2(...) do{ \
    sem_wait(&sem_zmq_logging); \
    if(debug_flag >=2) { \
        char _msg_log[1024]; \
        int _len = snprintf(_msg_log, sizeof(_msg_log), __VA_ARGS__); \
        if(_len > 0) { \
            zmq_send(logging_publisher,_msg_log,strlen(_msg_log),0); \
            printf("DEBUG LVL 2: %s ",_msg_log); \
        } \
    } \
    sem_post(&sem_zmq_logging); \
} while(0)  

#endif

/************************** Main Struct Definition *****************************/

struct DPB_I2cSensors{

	struct I2cDevice dev_pcb_temp;
	struct I2cDevice dev_sfp0_2_volt;
	struct I2cDevice dev_sfp3_5_volt;
	struct I2cDevice dev_som_volt;
    struct I2cDevice dev_sfp_A0[6];
    struct I2cDevice dev_sfp_A2[6];
    struct I2cDevice dev_pll_si5345;
};
/******************************************************************************
*Local Semaphores.
****************************************************************************/
/** @defgroup semaph Local Semaphores
 *  Semaphores needed to synchronize the application execution and avoid race conditions
 *  @{
 */

/** @brief Semaphore to synchronize I2C Bus usage */
sem_t i2c_sync;

/** @brief Semaphore to synchronize GPIO file accesses */
sem_t file_sync;

/** @brief Semaphore to synchronize GPIO AND Ethernet file accesses */
sem_t alarm_sync;

/** @brief Semaphore to avoid race conditions when JSON validating */
sem_t sem_valid;

/** @brief Semaphore to avoid race conditions when reading from HV/LV serial port */
sem_t sem_hvlv;

/** @brief Semaphore to avoid race conditions when reading from Digitizer 0 serial port */
sem_t sem_dig0;

/** @brief Semaphore to avoid race conditions when reading from Digitizer 1 serial port */
sem_t sem_dig1;

/** @brief Semaphore to avoid incorrect alarm when switching back on a SFP module */
sem_t sem_sfp_switch;

/** @brief Semaphore to avoid race conditions in ZMQ socket sending logging */
sem_t sem_zmq_logging;

/** @} */

/******************************************************************************
*ZMQ Socket Initializer
****************************************************************************/
void *zmq_context ;
void *mon_publisher;
void *alarm_publisher ;
void *cmd_router;
void *logging_publisher;
void *config_router;
void *daq_readout_publisher;
void *bypass_cmd_router;
/************************** Function Prototypes ******************************/

int dpbsc_lib_init(struct DPB_I2cSensors *);
void dpbsc_lib_close(struct DPB_I2cSensors *);
int init_tempSensor (struct I2cDevice *);
int init_voltSensor (struct I2cDevice *);
int checksum_check(struct I2cDevice *,uint8_t,int);
int init_SFP_A0(struct I2cDevice *);
int init_SFP_A2(struct I2cDevice *);
int init_I2cSensors(struct DPB_I2cSensors *);
int stop_I2cSensors(struct DPB_I2cSensors *);
int init_semaphores();
int init_shared_memory();
int init_GPIO();
int read_shm(int *, char *, char *);
int xlnx_ams_read_temp(int *, int, float *);
int xlnx_ams_read_volt(int *, int, float *);
int xlnx_ams_set_limits(int, const char *, const char *, float);

/** @brief Number of cores of the APU (XCZU4CG: 2x Cortex-A53) */
#define APU_NUM_CORES 2
struct apu_usage_state {
	uint64_t busy[APU_NUM_CORES];	///< Busy ticks of each core in the previous sample
	uint64_t total[APU_NUM_CORES];	///< Total ticks of each core in the previous sample
	int valid;						///< 0 until the first sample has been taken
};
int apu_cpu_usage(struct apu_usage_state *, float *);
int mcp9844_read_temperature(struct DPB_I2cSensors *,float *);
int mcp9844_set_limits(struct DPB_I2cSensors *,int, float);
int mcp9844_set_config(struct DPB_I2cSensors *,uint8_t *,uint8_t *);
int mcp9844_interruptions(struct DPB_I2cSensors *, uint8_t );
int mcp9844_read_alarms(struct DPB_I2cSensors *);
int init_I2C_SFP(int, struct DPB_I2cSensors *);
int check_sfp_presence(struct DPB_I2cSensors *);
int sfp_avago_read_temperature(struct DPB_I2cSensors *,int , float *);
int sfp_avago_read_voltage(struct DPB_I2cSensors *,int , float *);
int sfp_avago_read_lbias_current(struct DPB_I2cSensors *,int, float *);
int sfp_avago_read_tx_av_optical_pwr(struct DPB_I2cSensors *,int, float *);
int sfp_avago_read_rx_av_optical_pwr(struct DPB_I2cSensors *,int, float *);
int sfp_avago_read_status(struct DPB_I2cSensors *,int ,uint8_t *);
int sfp_avago_status_interruptions(uint8_t, int);
int sfp_avago_alarms_interruptions(struct DPB_I2cSensors *,uint16_t , int );
int sfp_avago_read_alarms(struct DPB_I2cSensors *,int ) ;
int ina3221_get_voltage(struct DPB_I2cSensors *,int , float *);
int ina3221_get_current(struct DPB_I2cSensors *,int , float *);
int ina3221_critical_interruptions(struct DPB_I2cSensors *,uint16_t , int );
int ina3221_warning_interruptions(struct DPB_I2cSensors *,uint16_t , int );
int ina3221_read_alarms(struct DPB_I2cSensors *,int);
int ina3221_set_limits(struct DPB_I2cSensors *,int ,int ,int  ,float );
int ina3221_set_config(struct DPB_I2cSensors *,uint8_t *,uint8_t *, int );
int reset_PLL_Si5345(struct DPB_I2cSensors *);
int parsing_mon_channel_data_into_object(json_object *, int, const char *, float);
int parsing_mon_channel_status_into_object(json_object *, int, const char *, int);
int parsing_mon_channel_string_into_object(json_object *, int, const char *, char*);
int parsing_mon_environment_data_into_object(json_object *, const char *, float);
int parsing_mon_channel_integer_into_object(json_object *, int, const char *, int);
int parsing_mon_environment_integer_into_object(json_object *, const char *, int);
int parsing_mon_environment_status_into_object(json_object *, const char *, int);
int parsing_mon_environment_string_into_object(json_object *,const char *, char *);
int alarm_json (const char*, const char *, const char *, int , float ,uint64_t ,const char *);
int status_alarm_json (const char *,const char *, int ,uint64_t ,const char *, const char *);
int command_response_json (int ,float,char *);
int command_status_response_json (int ,int,char *);
int json_schema_validate (const char *,const char *, const char *);
int get_GPIO_base_address(int *);
int write_GPIO(int , int );
int write_GPIO_edge(int, char*);
int read_GPIO(int, int *);
int poll_GPIO(int, int, int *);
void unexport_GPIO();
int eth_link_status (const char *,int *);
int eth_link_status_config (const char *, int );
int eth_slave_select_config (const char *);
int eth_slave_status (char *);
int eth_down_alarm(const char *,int *);
int aurora_down_alarm(int ,int *);
int pll_not_locked_alarm();
int tdm_not_locked_alarm(struct DPB_I2cSensors *);
int zmq_socket_init ();
int zmq_socket_destroy();
char* command_parse(const char *key);
bool config_parse(const char *);
bool config_parse_ordered(const char *);
int config_search_for_cmd(const char *, const char *, int, const char *, char *);
bool config_get();
int dpb_command_handling(struct DPB_I2cSensors *, char **, int,char *);
int dig_get_calib_values(int);
int dig_command_handling(int, char *, char *);
int dig_command_translation(char *, char **, int);
int dig_command_response(char *, char *, int, char **);
int hv_lv_command_handling(char *, char *, char *);
int hv_lv_command_translation(char *, char **, int);
int hv_lv_command_response(char *, char *,int, char **);
int command_response_string_json(int, char *, char*);
int setup_serial_port(int);
int hv_read_alarms(void);
int populate_hv_hash_table(int, const char **, const char **);
int populate_lv_hash_table(int, const char **, const char **);
int populate_dig_hash_table(int, const char **);
int get_hv_hash_table_command(char *, char *);
int get_lv_hash_table_command(char *, char *);
int get_dig_hash_table_command(char **, int *);
int inList(int, int*, int);
void atexit_function();
int gen_uuid(char *);
int bme280_get_temp(char *,char *,int32_t *, float *);
int bme280_get_press(char *,char *,int32_t *,float *);
int bme280_get_relhum(char *,char *,int32_t *,float *);
int check_digs_presence();
int check_hv_lv_presence();
int read_uio(int, void*);
int write_uio(int, uint32_t);
uint64_t timestamp_ms(void);

/******************************************************************************/
/************************** Constant Definitions *****************************/
#define INA3221_NUM_CHAN 3
#define AMS_TEMP_NUM_CHAN 3
#define AMS_VOLT_NUM_CHAN 21
#define SERIAL_PORT_TIMEOUT 20 //20 deciseconds
#define SERIAL_PORT_RETRIES 5
#define SFP_NUM 6
#define DIGITIZER_0 0
#define DIGITIZER_1 1
#define CSU_MULTIBOOT_REGISTER_OFFSET 0x00FFCA0010 

#ifdef DAQ_MODE
int daq_init_sc_vars();
#define DAQ_CMD_MAX_LEN 256
int daq_find_struct(const char *, const char *, char *);
bool daq_stop_acquisition();
bool config_export(std::string &config_json);

#endif
/************************** Alarms File Descriptors *****************************/
/** @defgroup alarmsfd Alarms File Descriptors
 *  Some file descriptors for alarms as universal variables
 *  @{
 */
/** @brief Dig0 Main Aurora Link up */
int dig0_aurora_main_fd;
/** @brief Dig0 Backup Aurora Link up */
int dig0_aurora_backup_fd;
/** @brief Dig1 Main Aurora Link up */
int dig1_aurora_main_fd;
/** @brief Dig1 Backup Aurora Link up */
int dig1_aurora_backup_fd;
/** @brief PLL Locked */
int pll_locked_fd;
/** @brief TDM-DPB Locked */
int tdm_locked_fd;
/** @} */

/************************** Alarms File Values *****************************/
/** @defgroup alarmsfd Alarms File Values
 *  Values for some GPIOs as universal variables
 *  @{
 */
/** @brief Dig0 Main Aurora Link up */
int dig0_aurora_main_val = 0;
/** @brief Dig0 Backup Aurora Link up */
int dig0_aurora_backup_val = 0;
/** @brief Dig1 Main Aurora Link up */
int dig1_aurora_main_val = 0;
/** @brief Dig1 Backup Aurora Link up */
int dig1_aurora_backup_val = 0;
/** @brief PLL Locked */
int pll_locked_val = 0;
/** @brief TDM-DPB Locked */
int tdm_locked_val = 0;
/** @} */

/************************** Custom Errors Definitions *****************************/
/** @defgroup err Custom Error Flags
 *  Custom error flags for the application
 *  @{
 */
/** @brief Error command not valid */
#define EINCMD 35
/** @brief Error SET commnad not successful */
#define ERRSET 36
/** @brief Error READ command not successful */
#define ERRREAD 37
/** @brief Alarm triggered */
#define ALARMTRG 38
/** @} */
/************************** Global Flags Definitions *****************************/
int eth0_flag = 1;
int eth1_flag = 1;
int eths_shutdown[2] = {0,0};   //Indicates if the ethernet links are shutdown by configuration
int dig0_main_flag = 1;
int dig1_main_flag = 1;
int dig0_backup_flag = 1;
int dig1_backup_flag = 1;
int lv_connected = 0;
int hv_connected = 0;
int dig0_connected = 0;
int dig1_connected = 0;
int hv_lv_used = 0;
int dig0_used = 0;
int dig1_used = 0;
int count_fails_until_success = 0;
int count_since_reset = 0;
int daq_flag = 0;
int debug_flag = 0; //Debug flag to control the debug level of the application
int dma_flag = 0; //DMA flag to indicate if DMA is enabled or not
int dma_source_flag = 0; //DMA source flag to indicate the source of the DMA transfers

/************************** SFP Related Variables *****************************/
/** @defgroup SFP_I2C SFP Related Variables
 *  Definitions of SFP Variables
 *  @{
 */
/** @brief Alarm mask */
uint16_t alarms_mask[6] = {0,0,0,0,0,0};
/** @brief Status mask */
uint8_t status_mask[6] = {0,0,0,0,0,0};
/** @brief SFP I2C String array */
const char *sfp_i2c_locations[6] = {"/dev/i2c-6","/dev/i2c-10","/dev/i2c-8","/dev/i2c-12","/dev/i2c-9","/dev/i2c-13"};
/** @brief SFP connected array */
int sfp_connected[SFP_NUM] = {0,0,0,0,0,0};
/** @brief I2C Sensor Data */
struct DPB_I2cSensors data;
/** @brief SFP switch turned on array. All SFPs are assumed to be ON at the start of the application */
int sfp_switch_on[SFP_NUM] = {1,1,1,1,1,1};
/** @} */

/************************** Serial Port Related Variables *****************************/
/** @defgroup Serial_Vars Serial Port Related Variables
 *  Definitions of Serial Port Variables
 *  @{
 */
/** @brief Uart Lite 1 (Dig0) flag. Used for not sending many times the same alarm */
uint16_t UL1_flag = 0;
/** @brief Uart Lite 2 (Dig1) flag. Used for not sending many times the same alarm */
uint16_t UL2_flag = 0;
/** @brief Uart Lite 3 (RS485 Driver 0) flag. Used for not sending many times the same alarm */
uint16_t UL3_flag = 0;
/** @brief Uart Lite 4 (RS485 Driver 1) flag. Used for not sending many times the same alarm */
uint16_t UL4_flag = 0;
/** @brief hv lv sleep delay for waiting before returning from the function in microseconds*/
int hv_lv_sleep_delay = 0;
/** @} */
/************************** GPIO Pins Definitions *****************************/
/** @defgroup GPIO GPIO pins
 *  GPIO pins definition
 *  @{
 */

/** @brief Total GPIOs used */
#define TOTAL_GPIO_NUMBER 76

/** @brief GPIO pins definition */
#define SFP0_PWR_ENA 0
#define SFP1_PWR_ENA 1
#define SFP2_PWR_ENA 2
#define SFP3_PWR_ENA 3
#define SFP4_PWR_ENA 4
#define SFP5_PWR_ENA 5
#define SFP0_TX_DIS 6
#define SFP1_TX_DIS 7
#define SFP2_TX_DIS 8
#define SFP3_TX_DIS 9
#define SFP4_TX_DIS 10
#define SFP5_TX_DIS 11
#define SFP0_RX_LOS 14
#define SFP1_RX_LOS 18
#define SFP2_RX_LOS 22
#define SFP3_RX_LOS 26
#define SFP4_RX_LOS 30
#define SFP5_RX_LOS 34
#define DIG0_MAIN_AURORA_LINK 40
#define DIG0_BACKUP_AURORA_LINK 41
#define DIG1_MAIN_AURORA_LINK 42
#define DIG1_BACKUP_AURORA_LINK 43
#define PLL_LOL_N 45
#define TDM_DPB_LOCK 46 
#define DMA_SOURCE 49 
#define DMA_ENABLE 57
#define I2C_MUX_RESET 67
#define DIG0_LINK_SEL 72
#define DIG1_LINK_SEL 73


/******************************************************************************
* HV and LV GPIOs for CPUs enables and RS485 Drivers
****************************************************************************/
#define LV_MAIN_CPU_GPIO_OFFSET             52
#define LV_BACKUP_CPU_GPIO_OFFSET           53
#define HV_MAIN_CPU_GPIO_OFFSET             54
#define HV_BACKUP_CPU_GPIO_OFFSET           55
#define HVLV_DRV_ENABLE_PRI_GPIO_OFFSET     56
#define HVLV_DRV_ENABLE_SEC_GPIO_OFFSET     70
#define HVLV_RS485_PRI_PWR_EN_GPIO_OFFSET   68
#define HVLV_RS485_SEC_PWR_EN_GPIO_OFFSET   69

/** @} */
/******************************************************************************
* Temperature Sensor Register Set - Temperature value, alarm value and alarm flags.
****************************************************************************/
#define MCP9844_TEMP_UPPER_LIM_REG 0x2
#define MCP9844_TEMP_LOWER_LIM_REG 0x3
#define MCP9844_TEMP_CRIT_LIM_REG 0x4
#define MCP9844_TEMP_UPPER_LIM 0x0
#define MCP9844_TEMP_LOWER_LIM 0x1
#define MCP9844_TEMP_CRIT_LIM 0x2
#define MCP9844_TEMP_REG 0x5
/******************************************************************************
* Temperature Sensor Register Set - Configuration and resolution value.
****************************************************************************/
#define MCP9844_RES_REG 0x9
#define MCP9844_CONFIG_REG 0x1
/******************************************************************************
* Temperature Sensor Register Set - Manufacturer and device ID.
****************************************************************************/
#define MCP9844_MANUF_ID_REG 0x6
#define MCP9844_DEVICE_ID_REG 0x7
/******************************************************************************
* SFP Register Set - Real Time Magnitudes.
****************************************************************************/
#define SFP_MSB_TEMP_REG 0x60
#define SFP_LSB_TEMP_REG 0x61
#define SFP_MSB_VCC_REG 0x62
#define SFP_LSB_VCC_REG 0x63
#define SFP_MSB_TXBIAS_REG 0x64
#define SFP_LSB_TXBIAS_REG 0x65
#define SFP_MSB_TXPWR_REG 0x66
#define SFP_LSB_TXPWR_REG 0x67
#define SFP_MSB_RXPWR_REG 0x68
#define SFP_LSB_RXPWR_REG 0x69
/******************************************************************************
* SFP Register Set - Alarms.
****************************************************************************/
#define SFP_MSB_HTEMP_ALARM_REG 0x0
#define SFP_LSB_HTEMP_ALARM_REG 0x1
#define SFP_MSB_LTEMP_ALARM_REG 0x2
#define SFP_LSB_LTEMP_ALARM_REG 0x3
#define SFP_MSB_HVCC_ALARM_REG 0x8
#define SFP_LSB_HVCC_ALARM_REG 0x9
#define SFP_MSB_LVCC_ALARM_REG 0xA
#define SFP_LSB_LVCC_ALARM_REG 0xB
#define SFP_MSB_HTXBIAS_ALARM_REG 0x10
#define SFP_LSB_HTXBIAS_ALARM_REG 0x11
#define SFP_MSB_LTXBIAS_ALARM_REG 0x12
#define SFP_LSB_LTXBIAS_ALARM_REG 0x13
#define SFP_MSB_HTXPWR_ALARM_REG 0x18
#define SFP_LSB_HTXPWR_ALARM_REG 0x19
#define SFP_MSB_LTXPWR_ALARM_REG 0x1A
#define SFP_LSB_LTXPWR_ALARM_REG 0x1B
#define SFP_MSB_HRXPWR_ALARM_REG 0x20
#define SFP_LSB_HRXPWR_ALARM_REG 0x21
#define SFP_MSB_LRXPWR_ALARM_REG 0x22
#define SFP_LSB_LRXPWR_ALARM_REG 0x23
/******************************************************************************
* SFP Register Set - Warnings.
****************************************************************************/
#define SFP_MSB_HTEMP_WARN_REG 0x4
#define SFP_LSB_HTEMP_WARN_REG 0x5
#define SFP_MSB_LTEMP_WARN_REG 0x6
#define SFP_LSB_LTEMP_WARN_REG 0x7
#define SFP_MSB_HVCC_WARN_REG 0xC
#define SFP_LSB_HVCC_WARN_REG 0xD
#define SFP_MSB_LVCC_WARN_REG 0xE
#define SFP_LSB_LVCC_WARN_REG 0xF
#define SFP_MSB_HTXBIAS_WARN_REG 0x14
#define SFP_LSB_HTXBIAS_WARN_REG 0x15
#define SFP_MSB_LTXBIAS_WARN_REG 0x16
#define SFP_LSB_LTXBIAS_WARN_REG 0x17
#define SFP_MSB_HTXPWR_WARN_REG 0xC
#define SFP_LSB_HTXPWR_WARN_REG 0xD
#define SFP_MSB_LTXPWR_WARN_REG 0xE
#define SFP_LSB_LTXPWR_WARN_REG 0xF
#define SFP_MSB_HRXPWR_WARN_REG 0x24
#define SFP_LSB_HRXPWR_WARN_REG 0x25
#define SFP_MSB_LRXPWR_WARN_REG 0x26
#define SFP_LSB_LRXPWR_WARN_REG 0x27
/******************************************************************************
* SFP Register Set - Status and flags.
****************************************************************************/
#define SFP_PHYS_DEV 0x0
#define SFP_FUNCT 0x1
#define SFP_CHECKSUM2_A0 0x40
#define SFP_STAT_REG 0x6E
#define SFP_FLG1_REG 0x70
#define SFP_FLG2_REG 0x71
#define SFP_FLG3_REG 0x74
#define SFP_FLG4_REG 0x75
/******************************************************************************
* Voltage and Current Sensor Register Set - Shunt and bus voltages
****************************************************************************/
#define INA3221_SHUNT_VOLTAGE_1_REG 0x1
#define INA3221_BUS_VOLTAGE_1_REG 0x2
#define INA3221_SHUNT_VOLTAGE_2_REG 0x3
#define INA3221_BUS_VOLTAGE_2_REG 0x4
#define INA3221_SHUNT_VOLTAGE_3_REG 0x5
#define INA3221_BUS_VOLTAGE_3_REG 0x6
/******************************************************************************
* Voltage and Current Sensor Register Set - Warnings and critical alerts
****************************************************************************/
#define INA3221_SHUNT_VOLTAGE_CRIT1_REG 0x7
#define INA3221_SHUNT_VOLTAGE_WARN1_REG 0x8
#define INA3221_SHUNT_VOLTAGE_CRIT2_REG 0x9
#define INA3221_SHUNT_VOLTAGE_WARN2_REG 0xA
#define INA3221_SHUNT_VOLTAGE_CRIT3_REG 0xB
#define INA3221_SHUNT_VOLTAGE_WARN3_REG 0xC
#define INA3221_CH1 0x0
#define INA3221_CH2 0x1
#define INA3221_CH3 0x2
/******************************************************************************
* Voltage and Current Sensor Register Set - Device Configuration, alert status configuration and enabling
****************************************************************************/
#define INA3221_CONFIG_REG 0x0
#define INA3221_MASK_ENA_REG 0xF
/******************************************************************************
* Voltage and Current Sensor Register Set - Manufacturer and device ID.
****************************************************************************/
#define INA3221_MANUF_ID_REG 0xFE
#define INA3221_DIE_ID_REG 0xFF
/******************************************************************************
* PLL SI5345 Register Set - Device Configuration
****************************************************************************/
#define SI5345_PAGE_REG 0x01
#define SI5345_RESET_REG 0x1C
/******************************************************************************
*SFP set.
****************************************************************************/
#define DEV_SFP0 0x0
#define DEV_SFP1 0x1
#define DEV_SFP2 0x2
#define DEV_SFP3 0x3
#define DEV_SFP4 0x4
#define DEV_SFP5 0x5
/******************************************************************************
*INA3221 set.
****************************************************************************/
#define DEV_SFP0_2_VOLT 0x0
#define DEV_SFP3_5_VOLT 0x1
#define DEV_SOM_VOLT 0x2
/******************************************************************************
*GPIO base address
****************************************************************************/
int GPIO_BASE_ADDRESS = 0;
#define POLL_GPIO POLLPRI | POLLERR 

/******************************************************************************
*UIO AXI Register Map
****************************************************************************/

#define UIO_SIZE "/sys/class/uio/uio4/maps/map0/size"
#define UIO_ADDR "/sys/class/uio/uio4/maps/map0/addr"
#define UIO_DEV "/dev/uio4"
enum UIO_AXIREG {
    REG_DPB_VER,
    REG_DPB_COMMIT_SHA,
    REG_DPB_COMMIT_DATE,
    REG_DMA_BUF_SIZE,
    REG_TIMING_LINK_SWITCH,
    REG_TIMING_MGT_MAIN_SWITCH,
    REG_TIMING_MGT_BACKUP_SWITCH,
    REG_RMON_CONFIG_TIMEBASE,
    REG_RMON_CONFIG_START,
    REG_RMON_DIG0,
    REG_RMON_DIG1,
    REG_RMON_DIG0_MUX,
    REG_RMON_DIG1_MUX,
    REG_RMON_DMA_SOURCE,
    REG_RMON_DMA
};
struct uio_axi_reg {
    uint32_t reg_name;
    uint32_t offset;
    uint32_t size;
};
struct uio_axi_reg uio_axi_regs[] = {
    {REG_DPB_VER,                   0x00000003,8}, // DPB Version
    {REG_DPB_COMMIT_SHA,            0x00000004,32}, // DPB Commit SHA
    {REG_DPB_COMMIT_DATE,           0x00000008,32}, // DPB Commit Date
    {REG_DMA_BUF_SIZE,              0x0000000C,32}, // DMA Buffer Size
    {REG_TIMING_LINK_SWITCH,        0x00000010,4}, // Timing Link Switch
    {REG_TIMING_MGT_MAIN_SWITCH,    0x00000011,4}, // Timing MGT Main Switch
    {REG_TIMING_MGT_BACKUP_SWITCH,  0x00000012,4},  // Timing MGT Backup Switch
    {REG_RMON_CONFIG_TIMEBASE,      0x00000014,16}, // RMON Config Register for Timebase
    {REG_RMON_CONFIG_START,         0x00000016,16}, // RMON Config Register for Start measurement
    {REG_RMON_DIG0,                 0x00000018,32}, // RMON Digitizer 0 Register
    {REG_RMON_DIG1,                 0x0000001C,32}, // RMON Digitizer 1 Register
    {REG_RMON_DIG0_MUX,             0x00000020,32}, // RMON Digitizer 0 MUX Register
    {REG_RMON_DIG1_MUX,             0x00000024,32}, // RMON Digitizer 1 MUX Register
    {REG_RMON_DMA_SOURCE,           0x00000028,32}, // RMON DMA Source Register
    {REG_RMON_DMA,                  0x0000002C,32}  // RMON DMA Register
};

/******************************************************************************
*Shared Memory.
****************************************************************************/
/** @defgroup shm Shared Memory
 *  Shared Memory content
 *  @{
 */
/** @brief Shared Memory key */
#define MEMORY_KEY 7890

/** @brief Shared Memory content */
struct wrapper
{
	/** @brief Catched event type */
    char ev_type[8];
	/** @brief Catched channel type */
    char ch_type[16];
	/** @brief Catched channel */
    int chn;
	/** @brief Catched event timestamp */
    __s64 tmpstmp;
	/** @brief Semaphore that indicates there is no event catched */
    sem_t empty;
	/** @brief Semaphore that indicates event has been catched */
    sem_t full;
	/** @brief Semaphore to synchronize IIO Event monitor with main application */
    sem_t ams_sync;
};
/** @brief Shared Memory ID */
int memoryID;
/** @brief Shared Memory segment */
struct wrapper *memory;
/** @} */

char dpb_sn[16];
uint32_t dpb_multiboot_reg = 0;

#define BIT(nr) (1UL << (nr))
/******************************************************************************
*AMS channel descriptor.
****************************************************************************/
const char *ams_channels[] = {
        "PS LPD Temperature",
        "PS FPD Temperature",
        "VCC PS LPD voltage",
        "VCC PS FPD voltage",
        "PS Aux voltage reference",
        "DDR I/O VCC voltage",
        "PS IO Bank 503 voltage",
        "PS IO Bank 500 voltage",
        "VCCO_PSIO1 voltage",
        "VCCO_PSIO2 voltage",
        "VCC_PS_GTR voltage",
        "VTT_PS_GTR voltage",
        "VCC_PSADC voltage",
        "PL Temperature",
        "PL Internal voltage",
        "PL Auxiliary voltage",
        "ADC Reference P+ voltage",
        "ADC Reference N- voltage",
        "PL Block RAM voltage",
        "LPD Internal voltage",
        "FPD Internal voltage",
        "PS Auxiliary voltage",
        "PL VCCADC voltage"
    };

/******************************************************************************
Configuration Data.
****************************************************************************/

struct config_element {
    char board[8];
    const char *json_word;
    int env_chan;
    const char *magnitude;
    int chan_n;
};

struct config_element config_variables[] = {
    {"LV", "status", CHAN_PARAM, "SET_LV_STATUS", 8},
    {"LV", "cpumain", ENV_PARAM, "SET_LV_CPU_MAIN", 0},
    {"LV", "cpubackup", ENV_PARAM, "SET_LV_CPU_BACKUP", 0},
    {"LV", "rs485driver", ENV_PARAM, "SET_LV_RS485", 0},

    {"HV", "status", CHAN_PARAM, "SET_HV_STATUS", 24},
    {"HV", "voltage", CHAN_PARAM, "SET_HV_VOLT", 24},
    {"HV", "current", CHAN_PARAM, "SET_HV_CURR", 24},
    {"HV", "rampup", CHAN_PARAM, "SET_HV_RAMPUP", 24},
    {"HV", "rampdown", CHAN_PARAM, "SET_HV_RAMPDOWN", 24},
    {"HV", "trip", CHAN_PARAM, "SET_HV_TRIP", 24},
    {"HV", "cpumain", ENV_PARAM, "SET_HV_CPU_MAIN", 0},
    {"HV", "cpubackup", ENV_PARAM, "SET_HV_CPU_BACKUP", 0},
    {"HV", "rs485driver", ENV_PARAM, "SET_HV_RS485", 0},

    {"Dig0", "chcontrol", CHAN_PARAM, "SET_DIG0_CHCONTROL", 18},
    {"Dig0", "disctres", CHAN_PARAM, "SET_DIG0_DISCTRES", 18},
    {"Dig0", "inttime", CHAN_PARAM, "SET_DIG0_INTTIME", 18},
    {"Dig0", "calib", CHAN_PARAM, "SET_DIG0_CALIBEN", 18},
    {"Dig0", "calibtype", ENV_PARAM, "SET_DIG0_CALIBTYPE", 0},
    {"Dig0", "calibmute", ENV_PARAM, "SET_DIG0_CALIBMUTE", 0},
    {"Dig0", "calibper", ENV_PARAM, "SET_DIG0_CALIBPER", 0},
    {"Dig0", "calibpwr", ENV_PARAM, "SET_DIG0_CALIBPWR", 0},
    {"Dig0", "demux", ENV_PARAM, "SET_DIG0_DEMUX", 0},
    {"Dig0", "caliblen", ENV_PARAM, "SET_DIG0_CALIBLEN", 0},
    {"Dig0", "calibamp", ENV_PARAM, "SET_DIG0_CALIBAMP", 0},
    {"Dig0", "calibpdn", ENV_PARAM, "SET_DIG0_CALIBPDN", 0},
    {"Dig0", "calibsen", ENV_PARAM, "SET_DIG0_CALIBSEN", 0},
    {"Dig0", "odsel", ENV_PARAM, "SET_DIG0_ODSEL", 0},
    {"Dig0", "psc", ENV_PARAM, "SET_DIG0_PSC", 0},
    {"Dig0", "festatus", CHAN_PARAM, "SET_DIG0_FESTATUS", 18},
    {"Dig0", "daqstatus", CHAN_PARAM, "SET_DIG0_DAQSTATUS", 18},
    {"Dig0", "pedtype", CHAN_PARAM, "SET_DIG0_PEDTYPE", 18},
    {"Dig0", "pedstag", ENV_PARAM, "SET_DIG0_PEDSTAG", 0},
    {"Dig0", "clock", ENV_PARAM, "SET_DIG0_CLOCK", 0},
    {"Dig0", "rmont", ENV_PARAM, "SET_DIG0_RMONT", 0},
    {"Dig0", "deadtime", CHAN_PARAM, "SET_DIG0_DEADTIME", 18},
    {"Dig0", "calibgain", ENV_PARAM, "SET_DIG0_CALIBGAIN", 0},
    {"Dig0", "5v0a", ENV_PARAM, "SET_DIG0_5V0A", 0},
    {"Dig0", "5v0e", ENV_PARAM, "SET_DIG0_5V0E", 0},
    {"Dig0", "tbreg", ENV_PARAM, "SET_DIG0_TBREG", 0},
    {"Dig0", "linksel", ENV_PARAM, "SET_DIG0_LINKSEL", 0},

    {"Dig1", "chcontrol", CHAN_PARAM, "SET_DIG1_CHCONTROL", 18},
    {"Dig1", "disctres", CHAN_PARAM, "SET_DIG1_DISCTRES", 18},
    {"Dig1", "inttime", CHAN_PARAM, "SET_DIG1_INTTIME", 18},
    {"Dig1", "calib", CHAN_PARAM, "SET_DIG1_CALIBEN", 18},
    {"Dig1", "calibtype", ENV_PARAM, "SET_DIG1_CALIBTYPE", 0},
    {"Dig1", "calibper", ENV_PARAM, "SET_DIG1_CALIBPER", 0},
    {"Dig1", "calibpwr", ENV_PARAM, "SET_DIG1_CALIBPWR", 0},
    {"Dig1", "demux", ENV_PARAM, "SET_DIG1_DEMUX", 0},
    {"Dig1", "caliblen", ENV_PARAM, "SET_DIG1_CALIBLEN", 0},
    {"Dig1", "calibamp", ENV_PARAM, "SET_DIG1_CALIBAMP", 0},
    {"Dig1", "calibpdn", ENV_PARAM, "SET_DIG1_CALIBPDN", 0},
    {"Dig1", "calibmute", ENV_PARAM, "SET_DIG1_CALIBMUTE", 0},
    {"Dig1", "calibsen", ENV_PARAM, "SET_DIG1_CALIBSEN", 0},
    {"Dig1", "odsel", ENV_PARAM, "SET_DIG1_ODSEL", 0},
    {"Dig1", "psc", ENV_PARAM, "SET_DIG1_PSC", 0},
    {"Dig1", "festatus", CHAN_PARAM, "SET_DIG1_FESTATUS", 18},
    {"Dig1", "daqstatus", CHAN_PARAM, "SET_DIG1_DAQSTATUS", 18},
    {"Dig1", "pedtype", CHAN_PARAM, "SET_DIG1_PEDTYPE", 18},
    {"Dig1", "pedstag", ENV_PARAM, "SET_DIG1_PEDSTAG", 0},
    {"Dig1", "clock", ENV_PARAM, "SET_DIG1_CLOCK", 0},
    {"Dig1", "rmont", ENV_PARAM, "SET_DIG1_RMONT", 0},
    {"Dig1", "deadtime", CHAN_PARAM, "SET_DIG1_DEADTIME", 18},
    {"Dig1", "calibgain", ENV_PARAM, "SET_DIG1_CALIBGAIN", 0},
    {"Dig1", "5v0a", ENV_PARAM, "SET_DIG1_5V0A", 0},
    {"Dig1", "5v0e", ENV_PARAM, "SET_DIG1_5V0E", 0},
    {"Dig1", "tbreg", ENV_PARAM, "SET_DIG1_TBREG", 0},
    {"Dig1", "linksel", ENV_PARAM, "SET_DIG1_LINKSEL", 0},

    {"DPB", "status", CHAN_PARAM, "SET_DPB_STATUS", 6},
    {"DPB", "ethmain", ENV_PARAM, "SET_DPB_STATUS_ETH0", 0},
    {"DPB", "ethbackup", ENV_PARAM, "SET_DPB_STATUS_ETH1", 0},
    {"DPB", "ethslave", ENV_PARAM, "SET_DPB_ETHSLAVE", 0},
    {"DPB", "pcbtemplim", ENV_PARAM, "SET_DPB_TEMP_PCB", 0},
    {"DPB", "fpgatemplim", ENV_PARAM, "SET_DPB_TEMP_FPGA", 0},
    {"DPB", "lpdcputemplim", ENV_PARAM, "SET_DPB_TEMP_LPDCPU", 0},
    {"DPB", "fpdcputemplim", ENV_PARAM, "SET_DPB_TEMP_FPDCPU", 0},
    {"DPB", "lpdcpuvoltlim", ENV_PARAM, "SET_DPB_VOLT_LPDCPU", 0},
    {"DPB", "fpdcpuvoltlim", ENV_PARAM, "SET_DPB_VOLT_FPDCPU", 0},
    {"DPB", "templim", CHAN_PARAM, "SET_DPB_TEMP", 6},
    {"DPB", "currlim", CHAN_PARAM, "SET_DPB_CURR", 6},
    {"DPB", "12Vcurrlim", ENV_PARAM, "SET_DPB_CURR_12V", 0},
    {"DPB", "3V3currlim", ENV_PARAM, "SET_DPB_CURR_3V3", 0},
    {"DPB", "1V8currlim", ENV_PARAM, "SET_DPB_CURR_1V8", 0},
    {"DPB", "tdmlink", ENV_PARAM, "SET_DPB_TDMLINK", 0},
    {"DPB", "tdmtxmain", ENV_PARAM, "SET_DPB_TDMTX_MAIN", 0},
    {"DPB", "tdmtxbackup", ENV_PARAM, "SET_DPB_TDMTX_BACKUP", 0},
    {"DPB", "tdmrxmain", ENV_PARAM, "SET_DPB_TDMRX_MAIN", 0},
    {"DPB", "tdmrxbackup", ENV_PARAM, "SET_DPB_TDMRX_BACKUP", 0}, 
    {"DPB", "dmapktsize", ENV_PARAM, "SET_DPB_DMAPKT", 0},
    {"DPB", "dmasource", ENV_PARAM, "SET_DPB_DMASOURCE", 0},
    {"DPB", "rmontimebase", ENV_PARAM, "SET_DPB_RMON_TIMEBASE", 0}
}; 

#define MAX_CONFIG_SIZE 32768
/** @brief JSON variable to store current configuration */
char config_to_apply[MAX_CONFIG_SIZE];
/******************************************************************************
LV Command Data.
****************************************************************************/
#define LV_CMD_TABLE_SIZE (sizeof(lv_daq_words)/sizeof(lv_daq_words[0]) - 1)

const char *lv_daq_words[] = {
	"BDSNUM",
    "BDFWVER",
    "TEMP",
    "BCMTEMP",
    "RELHUM",
    "PRESS",
    "WLEAK",
    "STATUS",
    "VOLT",
    "CURR",
    NULL
};

const char *lv_board_words[] = {
	"BDSNUM",
    "BDFREL",
    "BDTEMP",
    "BCTEMP",
    "RH",
    "PRESSURE",
    "H2OALARM",
    "SDEN",
    "VMON",
    "IMON"
};

const char *lv_mag_names[] = {
	"bdsnum",
    "bdfwver",
    "boardtemp",
    "bcmtemp",
    "relathumidity",
    "pressure",
    "waterleak",
    "status",
    "voltage",
    "current"
};

/** @brief  Detected LV Serial Number */
char LV_SN[8];

/** @brief  Detected LV Firmware Number */
char LV_FW[8];

/** @brief Selected RS485 driver for LV */
char lv_rs485_driver[32];

/******************************************************************************
HV Command Data.
****************************************************************************/

#define HV_CMD_TABLE_SIZE (sizeof(hv_daq_words)/sizeof(hv_daq_words[0]) - 1)

const char *hv_daq_words[] = {
	"BDSNUM",
    "BDFWVER",
	"TEMP",
    "STATUS",
    "VOLT",
    "VOLTSET",
    "CURR",
    "ISET",
    "PW",
    "CHANTEMP",
    "RAMPUP",
    "RAMPDOWN",
    "TRIP",
    "CHANERR",
    "SDVOLT",
    "SDCURR",
    NULL
};

const char *hv_board_words[] = {
	"BDSNUM",
    "BDFREL",
	"BDTEMP",
    "STATUS",
    "VMON",
    "VSET",
    "IMON",
    "ISET",
    "PW",
    "TEMP",
    "RUP",
    "RDWN",
    "TRIP",
    "STATUS",
    "SDVMON",
    "SDIMON"
};

const char *hv_mag_names[] = {
	"bdsnum",
    "bdfwver",
	"boardtemp",
    "status",
    "voltage", 
    "voltageset",
    "current" , 
    "currentset",
    "powered", 
    "temperature",
    "rampup" , 
    "rampdown" ,
    "trip", 
    "chanerr",
    "sdvolt",
    "sdcurr"
};

 /** @brief Step down channels */
int hv_sd_channels[] = {0,1,6,7,12,13,18,19};

/** @brief  Detected HV Serial Number */
char HV_SN[8];

/** @brief  Detected HV Firmware Number */
char HV_FW[8];

/** @brief  Selected RS485 driver for HV */
char hv_rs485_driver[32];

/******************************************************************************
Digitizer Command Data.
****************************************************************************/

#define DIG_STANDARD_CMD_TABLE_SIZE (sizeof(dig_dpb_words)/sizeof(dig_dpb_words[0]) - 1)

const char *dig_dpb_words[] = {
	"READ DISCTRES",
	"SET DISCTRES",
    "SET DISCTRES ALL",
    "READ INTTIME",
    "SET INTTIME",
    "SET INTTIME ALL",
    "READ DEADTIME",
    "SET DEADTIME",
    "SET DEADTIME ALL",
    "SET CALIBTYPE",
    "SET CALIBEN",
    "SET CALIBPWR",
    "SET CALIBLEN",
    "SET CALIBAMP",
    "READ CALIBAMP",
    "SET CALIBPDN",
    "SET CALIBMUTE",
    "SET CALIBSEN",
    "SET CALIBPER",
    "SET CALIBGAIN",
    "READ LGCHRG",
    "READ LGCHRGSUM",
    "READ HGCHRG",
    "READ HGCHRGSUM",
    "READ STATUS", 
    "READ CHCONTROL",
    "SET CHCONTROL",
    "SET FESTATUS ON",
    "SET FESTATUS OFF",
    "SET DAQSTATUS ON",
    "SET DAQSTATUS OFF",
    "READ FMON",
    "SET FESTATUS ALL ON",
    "SET FESTATUS ALL OFF",
    "SET DAQSTATUS ALL ON",
    "SET DAQSTATUS ALL OFF",
    "SET TDCRST",
    "SET DEMUX",
    "SET PEDTYPE",
    "READ PEDTYPE",
    "SET PEDPERIOD",
    "READ PEDPERIOD",
    "SET PEDSTAG",
    "READ PEDSTAG",
    "SET ODSEL",
    "READ ODSEL",
    "READ ODSELN",
    "READ HWVER",
    "READ GWVER",
    "READ GWDATE",
    "READ SWVER",
    "READ BDSTATUS",
    "READ BDCONTROL",
    "READ UPTIME",
    "SET AURORARST",
    "SET CLOCK",
    "READ DAQCLOCK",
    "READ TLNLOCK",
    "SET PSC",
    "READ OUI",
    "READ EID",
    "READ RMONT",
    "SET RMONT",
    "READ RMONADC",
    "READ RMONTDC",
    "READ RMONFMT",
    "READ RMONMUX",
    "READ RMONRST",
    "SET RMONRUN",
    "SET RMON ON",
    "SET RMON OFF",
    "READ 3V3A",
    "READ 12VA",
    "READ I12V",
    "READ 5V0A",
    "READ 5V0F",
    "READ C12V",
    "READ I5VA",
    "READ I3V3A",
    "READ I12VA",
    "READ TFE",
    "READ TFPGA",
    "READ TPWR",
    "READ TFER",
    "READ TFPGAR",
    "READ TPWRR",
    "READ TCH0",
    "READ TCH11",
    "READ TCH0R",
    "READ TCH11R",
    "READ 5VOD",
    "READ I5VOD",
    "SET 5V0A",
    "SET 5V0E",
    "READ 5V0E",
    "SET TBREG",
    "READ TBREG",
    "READ TBST",
    "READ BME",
    "READ TEMP",
    "READ RELHUM",
    "READ PRESS",
    NULL
};
#define DIG_MON_BOARD_CODES_SIZE sizeof(dig_monitor_mag_board_codes)/sizeof(dig_monitor_mag_board_codes[0])
const int dig_monitor_mag_board_codes[] = {
    // Board monitoring
    HKDIG_GET_HW_VER,
    HKDIG_GET_GW_VER,
    HKDIG_GET_GW_DATE,
    HKDIG_GET_SW_VER,
    HKDIG_GET_BOARD_STATUS,
    HKDIG_GET_BOARD_CNTRL,
    HKDIG_GET_UPTIME,
    HKDIG_GET_RMON_PER,
    HKDIG_GET_RMON_MUX_N,
    HKDIG_GET_RMON_RST_N,
    HKDIG_GET_CLOCK,
    HKDIG_GET_TLNK_LOCK,
    HKDIG_GET_EEPROM_OUI,			// Returns EEPROM OUI code
	HKDIG_GET_EEPROM_EID,
    HKDIG_GET_BOARD_3V3A,
    HKDIG_GET_BOARD_12VA,
    HKDIG_GET_BOARD_I12V,
    HKDIG_GET_BOARD_5V0A,
    HKDIG_GET_BOARD_5V0F,
    HKDIG_GET_BOARD_C12V,
    HKDIG_GET_BOARD_I5VA,
    HKDIG_GET_BOARD_I3V3A,
    HKDIG_GET_BOARD_I12VA,
    HKDIG_GET_BOARD_TFE,
    HKDIG_GET_BOARD_TFPGA,
    HKDIG_GET_BOARD_TPWR,
    HKDIG_GET_PED_STAGGER,
    HKDIG_GET_PED_PERIOD,
    HKDIG_GET_BOARD_TCH0,
    HKDIG_GET_BOARD_TCH11,
    HKDIG_GET_BOARD_TCH0R,
    HKDIG_GET_BOARD_TCH11R,
    HKDIG_GET_BOARD_5VOD,
    HKDIG_GET_BOARD_I5VOD,
    HKDIG_GET_5V0A_EEPROM,
    HKDIG_GET_TB_REG,
    HKDIG_GET_TB_ST,
    HKDIG_GET_OD_SEL_REG,
	// BME280 commands
    HKDIG_GET_BME_DATA
};

#define DIG_MON_CHAN_CODES_SIZE sizeof(dig_monitor_mag_chan_codes)/sizeof(dig_monitor_mag_chan_codes[0])
const int dig_monitor_mag_chan_codes[] = {
    // Channel monitoring
    HKDIG_GET_THR_NUM,
    HKDIG_GET_IT_NUM,
    HKDIG_GET_DT_NUM,
    HKDIG_GET_CHN_STATUS,
    HKDIG_GET_CHN_CNTRL,
    HKDIG_GET_PED_ENABLE,
    HKDIG_GET_RMON_ADC_N,
    HKDIG_GET_RMON_TDC_N,
    HKDIG_GET_RMON_FMT_N,
    HKDIG_GET_CHN_LG_CHG,
    HKDIG_GET_CHN_HG_CHG
};

const char *dig_monitor_mag_board_names[] = {
    "HWVer",
	"GWVer",
    "GWDate",
    "SWVer",
    "BDStatus",
    "BDCntrl",
    "BDUptime",
    "RMONT",
    "RMONMUX",
    "RMONRST",
    "Clock",
    "TLock",
    "eepromoui",
    "eepromeid",
    "3V3A",
    "12VA",
    "I12V",
    "5V0A",
    "5V0F",
    "C12V",
    "I5VA",
    "I3V3A",
    "I12VA",
    "TFE",
    "TFPGA",
    "TPWR",
    "PEDSTAG",
    "PEDPERIOD",
    "tch0",
    "tch11",
    "tch0r",
    "tch11r",
    "5VOD",
    "I5VOD",
    "5V0AEEPROM",
    "TBREG",
    "TBST",
    "odsel",
    "bmedata"
};

const char *dig_monitor_mag_chan_names[] = {
	"disctres",
    "inttime",
    "deadtime",
    "status",
    "cntrl",
    "pedtype",
    "rmonadc",
    "rmontdc",
    "rmonfmt",
    "lgchg",
    "hgchg"
};

/** @brief Detected Dig0 Serial Number */
char DIG0_SN[32];
/** @brief  Detected Dig1 Serial Number */
char DIG1_SN[32];

/** @brief Dig0 Calibration temperature */
char dig0_calT[64];
/** @brief Dig0 Calibration pressure */
char dig0_calP[64];
/** @brief Dig0 Calibration humidity */
char dig0_calH[64];

/** @brief Dig1 Calibration temperature */
char dig1_calT[64];
/** @brief Dig1 Calibration pressure */
char dig1_calP[64];
/** @brief Dig1 Calibration humidity */
char dig1_calH[64];

/******************************************************************************
Hash Tables.
****************************************************************************/

struct cmd_uthash {
    char daq_word[16];                    /* key */
    char board_word[16];
    UT_hash_handle hh;         /* makes this structure hashable */
};

struct cmd_uthash *lv_cmd_table = NULL;   
struct cmd_uthash *hv_cmd_table = NULL;  

}

struct dig_uthash {
    char dpb_words[32];                    /* key */
    int dig_cmd_num;                    /* Digitizer command id */
    UT_hash_handle hh;         /* makes this structure hashable */
};

struct dig_uthash *dig_cmd_table = NULL; 
#endif
