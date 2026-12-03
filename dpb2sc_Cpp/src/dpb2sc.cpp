/************************** Libraries includes *****************************/
// COPacket includes
#include <common/protocols/COPacket/COPacket.hpp>
#include "daq_inter_obj.h"
#include <functional>
#include <string>
#include <stdexcept>

extern _COPacketCmdList HkDigCmdList;

std::string msg_cmd;

extern "C" {
#include "dpb2sc.h"
#include <execinfo.h>
void segmentation_handler(int );

//struct DPB_I2cSensors *i2c_data = NULL;
/************************** Init and Close functions ******************************/
/** @defgroup init_close Init and close functions
 *  Functions to initialize and close different elements required by the library. lib_init must be called before using any of the other functions
 *  @{
 */

/**
 * Initializes the DPB SC library.
 *
 * This function initializes various elements required by the library, such as semaphores, GPIO, I2C sensors, and shared memory.
 * It also handles device-specific initialization for DAQ mode or ZMQ sockets.
 *
 * @param data A pointer to a DPB_I2cSensors structure containing I2C sensor data.
 *
 * @return 0 on success, or an error code on failure.
 */
int dpbsc_lib_init(struct DPB_I2cSensors *data) {

	int rc = 0;
	int var_lock;
	debug_flag = 1;
	signal(SIGSEGV, segmentation_handler);
	rc = init_semaphores();
	if(rc)
		return rc;
	get_GPIO_base_address(&GPIO_BASE_ADDRESS);
	init_GPIO();
	zmq_context = zmq_ctx_new();
	if (!zmq_context) {
		printf("Error creating ZMQ context\r\n");
		return -1;
	}
	#ifdef DAQ_MODE
		std::string dev_name;
		char interface_config_file[64];
		strcpy(interface_config_file, "/home/petalinux/daq/InterfaceConfig");
		DAQ_Inter = new ToolFramework::DAQInterface(interface_config_file);
		dev_name = DAQ_Inter->GetDeviceName();
		const char *dev_name_c = dev_name.c_str();
		LOG_PRINTF("Interface successfully built with device %s \n",dev_name_c);
		DAQ_Inter->SetActive(false);
		DAQ_Inter->sc_vars["Status"]->SetValue("Initialising"); //setting status message
		// Set callback functions
		DAQ_Inter->SetChangeConfigFunc([](std::string config_json){ return config_parse_ordered(config_json.c_str()); });
		DAQ_Inter->SetExportConfigFunc(std::bind(config_export, std::placeholders::_1));
		DAQ_Inter->SetRunStopFunc(std::bind(daq_stop_acquisition));

		
	#else
		rc = zmq_socket_init(); //Initialize ZMQ Sockets
		if (rc) {
			DEBUG_PRINTF_1("Error initialising ZMQ sockets\r\n");
			return rc;
		}
	#endif
	
	// Initialize DAQ Readout Publisher for communicating with data taking app
	int sndhwm_data_control = 2;
	int linger = 0;
	size_t sndhwm_data_control_size = sizeof(sndhwm_data_control);
	size_t linger_size = sizeof(linger);
	daq_readout_publisher = zmq_socket(zmq_context, ZMQ_PUB);
    zmq_setsockopt(daq_readout_publisher, ZMQ_SNDHWM, &sndhwm_data_control, sndhwm_data_control_size);
    zmq_setsockopt(daq_readout_publisher, ZMQ_RCVHWM, &sndhwm_data_control, sndhwm_data_control_size);
    zmq_setsockopt (daq_readout_publisher, ZMQ_LINGER, &linger, linger_size);
    rc = zmq_connect(daq_readout_publisher, "tcp://127.0.0.1:4444");
	if (rc) {
		return rc;
	}
	rc = init_I2cSensors(data); //Initialize i2c sensors
	if (rc) {
		DEBUG_PRINTF_1("Error initialising I2C Sensors\r\n");
		return rc;
	}
	rc = init_shared_memory();
	if (rc) {
		DEBUG_PRINTF_1("Error initialising shared memory\r\n");
		return rc;
	}
	if(dig0_used){
		// try to create lock file in /var/lock
		var_lock = open("/var/lock/LCK..ttyUL1", O_CREAT | O_WRONLY | O_TRUNC | O_EXCL, 0644);
		if(var_lock < 0){
			LOG_PRINTF("Cannot lock file ttyUL1. Already in use by other process \n");
			return errno;
		}
		dprintf(var_lock, "%d\n", getpid());
		close(var_lock);
	}

	if(dig1_used){
		var_lock = open("/var/lock/LCK..ttyUL2", O_CREAT | O_WRONLY | O_TRUNC | O_EXCL, 0644);
		if(var_lock < 0){
			LOG_PRINTF("Cannot lock file ttyUL2. Already in use by other process \n");
			return errno;
		}
		dprintf(var_lock, "%d\n", getpid());
		close(var_lock);
	}

	if(hv_lv_used){
		// try to create lock file in /var/lock
		var_lock = open("/var/lock/LCK..ttyUL3", O_CREAT | O_WRONLY | O_TRUNC | O_EXCL, 0644);
		if(var_lock < 0){
			LOG_PRINTF("Cannot lock file ttyUL3. Already in use by other process \n");
			return errno;
		}
		dprintf(var_lock, "%d\n", getpid());
		close(var_lock);
		var_lock = open("/var/lock/LCK..ttyUL4", O_CREAT | O_WRONLY | O_TRUNC | O_EXCL, 0644);
		if(var_lock < 0){
			LOG_PRINTF("Cannot lock file ttyUL4. Already in use by other process \n");
			return errno;
		}
		dprintf(var_lock, "%d\n", getpid());
		close(var_lock);
	}
	// Populate all electronics hash tables
	populate_lv_hash_table(LV_CMD_TABLE_SIZE,lv_daq_words,lv_board_words);
	populate_hv_hash_table(HV_CMD_TABLE_SIZE,hv_daq_words,hv_board_words);
	populate_dig_hash_table(DIG_STANDARD_CMD_TABLE_SIZE, dig_dpb_words);

	// Enable RS485 driver to ttyUL3
	write_GPIO(HVLV_RS485_PRI_PWR_EN_GPIO_OFFSET,1);

	// Enable RS485 driver to ttyUL4
	write_GPIO(HVLV_RS485_SEC_PWR_EN_GPIO_OFFSET,1);

	// Use Main RS485 driver as default for HV and LV communication
	strcpy(hv_rs485_driver,"/dev/ttyUL3");
	strcpy(lv_rs485_driver,"/dev/ttyUL3");

	usleep(500000);

	// Read serial number
	LOG_PRINTF("DPB Slow Control Library\n");
	int fd_serial = open("/etc/dpb_serial_number", O_RDWR);
	if(fd_serial < 0){
		LOG_PRINTF("Error opening DPB serial number file\n");
	}
	else{
		read(fd_serial, dpb_sn, 8);
		LOG_PRINTF("DPB SN %s\n", dpb_sn);
		close(fd_serial);
	}

	// Read and check multiboot register
	int config_reg_fd = open("/sys/firmware/zynqmp/config_reg", O_RDWR);
	char multiboot_reg_offset_str[32];
	snprintf(multiboot_reg_offset_str, sizeof(multiboot_reg_offset_str), "0x%x", CSU_MULTIBOOT_REGISTER_OFFSET);
	write(config_reg_fd, multiboot_reg_offset_str, sizeof(multiboot_reg_offset_str));
	char multiboot_reg_value_str[32];
	lseek(config_reg_fd, 0, SEEK_SET);
	read(config_reg_fd, multiboot_reg_value_str, sizeof(multiboot_reg_value_str));
	dpb_multiboot_reg = strtoul(multiboot_reg_value_str, NULL, 16);
	if(dpb_multiboot_reg != 0){
		uint16_t backup_image_n = dpb_multiboot_reg >> 9;
		LOG_PRINTF("Warning: DPB loaded backup image %u. Multiboot register value: 0x%08X\n", backup_image_n, dpb_multiboot_reg);
	}
	else{
		LOG_PRINTF("DPB loaded primary image . Multiboot register value: 0x%08X\n", dpb_multiboot_reg);
	}

	// Enable HV LV Primary driver only
	write_GPIO(HVLV_DRV_ENABLE_PRI_GPIO_OFFSET,1);
	write_GPIO(HVLV_DRV_ENABLE_SEC_GPIO_OFFSET,0);
	usleep(1000000);
	// Disable Backup CPUs of both HV and LV
	write_GPIO(LV_BACKUP_CPU_GPIO_OFFSET,0);
	write_GPIO(HV_BACKUP_CPU_GPIO_OFFSET,0);
	usleep(1000000);
	//Enable Main CPUs of both HV and LV
	write_GPIO(LV_MAIN_CPU_GPIO_OFFSET,1);
	write_GPIO(HV_MAIN_CPU_GPIO_OFFSET,1);
	usleep(6000000);
	check_hv_lv_presence();
	if(hv_lv_used){
		int serial_port_fd;
		serial_port_fd = open(lv_rs485_driver,O_RDWR);
		flock(serial_port_fd, LOCK_EX);
		setup_serial_port(serial_port_fd);
		// Turn on the digitizers
		write(serial_port_fd, "$BD:0,$CMD:SET,CH:4,PAR:SDEN,VAL:ON\r\n", strlen("$BD:0,$CMD:SET,CH:4,PAR:SDEN,VAL:ON\r\n"));
		usleep(1000000);
		tcflush(serial_port_fd,TCIOFLUSH);
		write(serial_port_fd, "$BD:0,$CMD:SET,CH:6,PAR:SDEN,VAL:ON\r\n", strlen("$BD:0,$CMD:SET,CH:4,PAR:SDEN,VAL:ON\r\n"));
		usleep(1000000);
		tcflush(serial_port_fd,TCIOFLUSH);
    flock(serial_port_fd, LOCK_UN);
		close(serial_port_fd);
	}
	// FIXME: Wait for digitizers to be turned on (Very time consuming!)
	usleep(12000000);
	check_digs_presence();

	//TODO: Check if the data acquisition app is running
	#ifdef DAQ_MODE
		daq_init_sc_vars();
		DAQ_Inter->sc_vars["Status"]->SetValue("Ready");
		DAQ_Inter->SetActive(true);
		daq_flag = 1;
	#endif
	debug_flag = 0;
	return 0;
}
/**
 * Start Semaphores needed for library functions
 *
 *
 * @return Negative integer if start fails.If not, returns 0 and enables semaphores
 */
int init_semaphores(){
	int rc = 0;

	rc = sem_init(&sem_valid,1,1);
	if(rc){
		DEBUG_PRINTF_1("Error initialising semaphore valid\n");
		return rc;
	}
	rc = sem_init(&file_sync,1,1);
	if(rc){
		DEBUG_PRINTF_1("Error initialising semaphore for GPIO files\n");
		return rc;
	}
	sem_init(&i2c_sync,1,1);
	if(rc){
		DEBUG_PRINTF_1("Error initialising semaphore for I2C Devices\n");
		return rc;
	}
	sem_init(&alarm_sync,1,1);
	if(rc){
		DEBUG_PRINTF_1("Error initialising semaphore for Alarm files\n");
		return rc;
	}
	rc = sem_init(&sem_hvlv,1,1);
	if(rc){
		DEBUG_PRINTF_1("Error initialising semaphore HV LV\n");
		return rc;
	}
	rc = sem_init(&sem_dig0,1,1);
	if(rc){
		DEBUG_PRINTF_1("Error initialising semaphore Dig0\n");
		return rc;
	}
	rc = sem_init(&sem_dig1,1,1);
	if(rc){
		DEBUG_PRINTF_1("Error initialising semaphore Dig1\n");
		return rc;
	}
	rc = sem_init(&sem_sfp_switch,1,1);
	if(rc){
		DEBUG_PRINTF_1("Error initialising semaphore SFP Switch\n");
		return rc;
	}
	rc = sem_init(&sem_zmq_logging,1,1);
	if(rc){
		DEBUG_PRINTF_1("Error initialising semaphore SFP Switch\n");
		return rc;
	}
	return rc;
}

/**
 * Start Shared Memory needed for library functions
 *
 *
 * @return Negative integer if start fails.If not, returns 0 and enables shared memory
 */
int init_shared_memory() {

	int rc = 0;
	key_t sharedMemoryKey = MEMORY_KEY;

	memoryID = shmget(sharedMemoryKey, sizeof(struct wrapper), IPC_CREAT | 0600);
	if (memoryID == -1) {
		 perror("shmget(): Could not get shared memory segment");
		 return -1;
	}

	memory = static_cast<wrapper *>(shmat(memoryID, NULL, 0));
	if (memory == (void *) -1) {
		perror("shmat(): Could not map shared memory segment");
		return -1;
	}

	strcpy(memory->ev_type,"");
	strcpy(memory->ch_type,"");
	sem_init(&memory->ams_sync, 1, 0);
	sem_init(&memory->empty, 1, 1);
	sem_init(&memory->full, 1, 0);
	memory->chn = 0;
	memory->tmpstmp = 0;

	if (memoryID == -1) {
		perror("shmget(): ");
		return -1;
	 }
    return rc;
}

/**
 * Handles library closing, closing zmq context and removing sysfs GPIO folders
 *
 * @param void
 *
 * @return void
 */
void dpbsc_lib_close(struct DPB_I2cSensors *data) {
	// Close alarm fd
   close(dig0_aurora_main_fd);
   close(dig0_aurora_backup_fd);
   close(dig1_aurora_main_fd);
   close(dig1_aurora_backup_fd);
   close(pll_locked_fd);
   close(tdm_locked_fd);

   //Unexport all GPIOs
   unexport_GPIO();
   zmq_socket_destroy();
   // Release all locks
   if(dig0_used)
	   unlink("/var/lock/LCK..ttyUL1");
   if(dig1_used)
   	   unlink("/var/lock/LCK..ttyUL2");
	
   if(hv_lv_used){
	   unlink("/var/lock/LCK..ttyUL3");
	   unlink("/var/lock/LCK..ttyUL4");
   }
   //Stop I2C Sensors (before destroying the semaphores it may use)
   stop_I2cSensors(data);

   // Clear DAQ interface if in DAQ mode. Done before destroying sem_zmq_logging,
   // since LOG_PRINTF/DEBUG_PRINTF use it and send through DAQ_Inter
   #ifdef DAQ_MODE
   daq_flag = 0;
   DAQ_Inter->sc_vars["Status"]->SetValue("Terminated");
   DAQ_Inter->SetActive(false);
   DAQ_Inter->ClearState();
   delete DAQ_Inter;
   DAQ_Inter = nullptr;
   #endif

   //Destroy all semaphores
   sem_destroy(&i2c_sync);
   sem_destroy(&file_sync);
   sem_destroy(&alarm_sync);
   sem_destroy(&sem_valid);
   sem_destroy(&sem_hvlv);
   sem_destroy(&sem_dig0);
   sem_destroy(&sem_dig1);
   sem_destroy(&sem_sfp_switch);
   sem_destroy(&sem_zmq_logging);
   return;
}
/**
 * Handles the export of every single GPIO used for this library. This function is specific to the GPIOs instantiated in the DPB Zynq MPSoC and in use. Using TOTAL_GPIO_NUMBER and GPIO_BASE_ADDRESS to take care of this
 *
 * @param void
 *
 * @return void
 */
int init_GPIO(){

	int data = 0;
	int i = 0;
	char *arr[32];
	char *num_str;
	char cmd[64];
	int GPIO_num;
	for(int l=0; l<TOTAL_GPIO_NUMBER; l++){
		GPIO_num = (l + GPIO_BASE_ADDRESS);
		snprintf(cmd, sizeof(cmd), "echo %d > /sys/class/gpio/export", GPIO_num);
		system(cmd);

	}

	// Open alarms fd forever
	dig0_aurora_main_fd = open("/sys/class/gpio/gpio452/value",O_RDONLY);
	dig0_aurora_backup_fd = open("/sys/class/gpio/gpio453/value",O_RDONLY);
	dig1_aurora_main_fd = open("/sys/class/gpio/gpio454/value",O_RDONLY);
	dig1_aurora_backup_fd = open("/sys/class/gpio/gpio455/value",O_RDONLY);
	pll_locked_fd = open("/sys/class/gpio/gpio457/value",O_RDONLY);
	tdm_locked_fd = open("/sys/class/gpio/gpio458/value",O_RDONLY);
	return 0;
}

/** @} */

/************************** AMS Functions ******************************/
/** @defgroup ams Xilinx AMS Functions
 *  Functions to interact with Xilinx AMS SysFS to get on-chip slow control values
 *  @{
 */
/**
 * Reads temperature of n channels (channels specified in *chan) and stores the values in *res
 *
 * @param chan array which contain channels to measure
 * @param n number of channels to measure
 * @param res array where results are stored in
 *
 * @return Negative integer if reading fails.If not, returns 0 and the stored values in *res
 *
 * @note The resulting magnitude is obtained by applying the ADC conversion specified by Xilinx
 */
int xlnx_ams_read_temp(int *chan, int n, float *res){
	FILE *raw,*offset,*scale;
	for(int i=0;i<n;i++){

		char buffer [sizeof(chan[i])*8+1];
		snprintf(buffer, sizeof(buffer), "%d",chan[i]);
		char raw_str[128];
		char offset_str[128];
		char scale_str[128];

		strcpy(raw_str, "/sys/bus/iio/devices/iio:device0/in_temp");
		strcpy(offset_str, "/sys/bus/iio/devices/iio:device0/in_temp");
		strcpy(scale_str, "/sys/bus/iio/devices/iio:device0/in_temp");

		strcat(raw_str, buffer);
		strcat(offset_str, buffer);
		strcat(scale_str, buffer);

		strcat(raw_str, "_raw");
		strcat(offset_str, "_offset");
		strcat(scale_str, "_scale");

		raw = fopen(raw_str,"r");
		offset = fopen(offset_str,"r");
		scale = fopen(scale_str,"r");

		if((raw==NULL)|(offset==NULL)|(scale==NULL)){
			DEBUG_PRINTF_2("AMS Temperature file could not be opened!!! \n");/*Any of the files could not be opened*/
			fclose(raw);
			fclose(offset);
			fclose(scale);
			return -1;
			}
		else{
			fseek(raw, 0, SEEK_END);
			long fsize = ftell(raw);
			fseek(raw, 0, SEEK_SET);  /* same as rewind(f); */

			char *raw_string = static_cast<char *>(malloc(fsize + 1));
			fread(raw_string, fsize, 1, raw);

			fseek(offset, 0, SEEK_END);
			fsize = ftell(offset);
			fseek(offset, 0, SEEK_SET);  /* same as rewind(f); */

			char *offset_string = static_cast<char *>(malloc(fsize + 1));
			fread(offset_string, fsize, 1, offset);

			fseek(scale, 0, SEEK_END);
			fsize = ftell(scale);
			fseek(scale, 0, SEEK_SET);  /* same as rewind(f); */

			char *scale_string = static_cast<char *>(malloc(fsize + 1));
			fread(scale_string, fsize, 1, scale);

			float Temperature = (atof(scale_string) * (atof(raw_string) + atof(offset_string))) / 1024; //Apply ADC conversion to Temperature, Xilinx Specs
			free(offset_string);
			free(raw_string);
			free(scale_string);
			fclose(raw);
			fclose(offset);
			fclose(scale);
			res[i] = Temperature;
			//return 0;
			}
		}
		return 0;
	}
/**
 * Reads voltage of n channels (channels specified in *chan) and stores the values in *res
 *
 * @param chan array which contain channels to measure
 * @param n number of channels to measure
 * @param res array where results are stored in
 *
 * @return Negative integer if reading fails.If not, returns 0 and the stored values in *res
 *
 * @note The resulting magnitude is obtained by applying the ADC conversion specified by Xilinx
 */
int xlnx_ams_read_volt(int *chan, int n, float *res){
	FILE *raw,*scale;
	for(int i=0;i<n;i++){

		char buffer [sizeof(chan[i])*8+1];
		snprintf(buffer, sizeof(buffer), "%d",chan[i]);
		char raw_str[128];
		char scale_str[128];

		strcpy(raw_str, "/sys/bus/iio/devices/iio:device0/in_voltage");
		strcpy(scale_str, "/sys/bus/iio/devices/iio:device0/in_voltage");

		strcat(raw_str, buffer);
		strcat(scale_str, buffer);

		strcat(raw_str, "_raw");
		strcat(scale_str, "_scale");

		raw = fopen(raw_str,"r");
		scale = fopen(scale_str,"r");

		if((raw==NULL)|(scale==NULL)){
			DEBUG_PRINTF_2("AMS Voltage file could not be opened!!! \n");/*Any of the files could not be opened*/
			fclose(raw);
			fclose(scale);
			return -1;
			}
		else{

			fseek(raw, 0, SEEK_END);
			long fsize = ftell(raw);
			fseek(raw, 0, SEEK_SET);  /* same as rewind(f); */

			char *raw_string = static_cast<char *>(malloc(fsize + 1));
			fread(raw_string, fsize, 1, raw);

			fseek(scale, 0, SEEK_END);
			fsize = ftell(scale);
			fseek(scale, 0, SEEK_SET);  /* same as rewind(f); */

			char *scale_string = static_cast<char *>(malloc(fsize + 1));
			fread(scale_string, fsize, 1, scale);

			float Voltage = (atof(scale_string) * atof(raw_string)) / 1024; //Apply ADC conversion to Voltage, Xilinx Specs
			fclose(raw);
			fclose(scale);
			free(scale_string);
			free(raw_string);
			res[i] = Voltage;
			//return 0;
			}
		}
	return 0;
	}
/**
 * Determines the new limit of the alarm of the channel n
 *
 * @param chan channel whose alarm limit will be changed
 * @param ev_type string that determines the type of the event
 * @param ch_type string that determines the type of the channel
 * @param val value of the new limit
 *
 * @return Negative integer if setting fails, any file could not be opened or invalid argument.If not, returns 0 and the modifies the specified limit
 *
 */
int xlnx_ams_set_limits(int chan, const char *ev_type, const char *ch_type, float val){
	FILE *offset,*scale;

		char buffer [32];
		char offset_str[128];
		char thres_str[128];
		char scale_str[128];
		char adc_buff [8];
		long fsize;
		int thres;
		int adc_code;
		float aux;

		if(val<0) //Cannot be negative
			return -EINVAL;

		snprintf(buffer, sizeof(buffer), "%d",chan);

		strcpy(scale_str, "/sys/bus/iio/devices/iio:device0/in_");
		strcat(scale_str, ch_type);
		strcat(scale_str, buffer);
		strcat(scale_str, "_scale");

		strcpy(thres_str, "/sys/bus/iio/devices/iio:device0/events/in_");
		strcat(thres_str, ch_type);
		strcat(thres_str, buffer);
		strcat(thres_str, "_thresh_");
		strcat(thres_str, ev_type);
		strcat(thres_str, "_value");

		scale = fopen(scale_str,"r");
		thres = open(thres_str, O_WRONLY);

		if((scale==NULL)|(thres < 0)){
			DEBUG_PRINTF_2("AMS Voltage file could not be opened!!! \n");/*Any of the files could not be opened*/
			fclose(scale);
			return -1;
			}
		else{
			if(!strcmp("temp",ch_type)){
				strcpy(offset_str, "/sys/bus/iio/devices/iio:device0/in_");
				strcat(offset_str, ch_type);
				strcat(offset_str, buffer);
				strcat(offset_str, "_offset");
				offset = fopen(offset_str,"r");
				if(offset==NULL){
					fclose(scale);
					DEBUG_PRINTF_2("AMS Temperature file could not be opened!!! \n");/*Any of the files could not be opened*/
					return -1;
				}
				if(strcmp("rising",ev_type)){
					fclose(scale);
					fclose(offset);
					return -EINVAL;
				}
				fseek(offset, 0, SEEK_END);
				fsize = ftell(offset);
				fseek(offset, 0, SEEK_SET);  /* same as rewind(f); */

				char *offset_string = static_cast<char *>(malloc(fsize + 1));
				fread(offset_string, fsize, 1, offset);
				fseek(scale, 0, SEEK_END);
				fsize = ftell(scale);
				fseek(scale, 0, SEEK_SET);  /* same as rewind(f); */

				char *scale_string = static_cast<char *>(malloc(fsize + 1));
				fread(scale_string, fsize, 1, scale);

				fclose(scale);
				fclose(offset);
				aux = (1024*val)/atof(scale_string);

			    adc_code =  (int) aux - atof(offset_string);

				free(scale_string);
				free(offset_string);
			}
			else if(!strcmp("voltage",ch_type)){
				if((strcmp("rising",ev_type))&(strcmp("falling",ev_type))){
					return -EINVAL;
				}
				fseek(scale, 0, SEEK_END);
				fsize = ftell(scale);
				fseek(scale, 0, SEEK_SET);  /* same as rewind(f); */

				char *scale_string = static_cast<char *>(malloc(fsize + 1));
				fread(scale_string, fsize, 1, scale);
				aux = (1024*val)/atof(scale_string);

				adc_code = (int) aux;
				free(scale_string);
				fclose(scale);

				//return 0;
			}
			else{
				close(thres);
				return -EINVAL;}

			snprintf(adc_buff, sizeof(adc_buff), "%d",adc_code);
			write (thres, &adc_buff, sizeof(adc_buff));
			close(thres);
			}
	return 0;
	}
/**
 * Computes the usage of each APU core (Cortex-A53) from /proc/stat
 *
 * The usage is the percentage of time each core was busy since the previous call with the
 * same state, so calling it periodically gives the average usage over each period.
 * The first call only stores the sample and returns -EAGAIN.
 *
 * @param st State with the previous sample. Must be zero-initialized before the first call and kept by the caller
 * @param usage Array of APU_NUM_CORES elements where the usage of each core (0-100 %) is stored
 *
 * @return 0 if OK, -EAGAIN if there was no previous sample, -EINVAL on error
 */
int apu_cpu_usage(struct apu_usage_state *st, float *usage){
	uint64_t busy[APU_NUM_CORES];
	uint64_t total[APU_NUM_CORES];
	int found[APU_NUM_CORES] = {0};
	char line[256];

	if(st == NULL || usage == NULL){
		return -EINVAL;
	}
	FILE *stat_file = fopen("/proc/stat", "r");
	if(stat_file == NULL){
		DEBUG_PRINTF_2("Error: Failed to open /proc/stat\r\n");
		return -EINVAL;
	}
	// Per core lines: cpuN user nice system idle iowait irq softirq steal guest guest_nice
	while(fgets(line, sizeof(line), stat_file) != NULL){
		int core;
		unsigned long long user, nice, system, idle, iowait, irq, softirq, steal;
		if(strncmp(line, "cpu", 3) != 0){
			break;	// The cpu lines are always at the beginning of the file
		}
		if(line[3] < '0' || line[3] > '9'){
			continue;	// Aggregated "cpu" line of all cores
		}
		if(sscanf(line, "cpu%d %llu %llu %llu %llu %llu %llu %llu %llu",
				&core, &user, &nice, &system, &idle, &iowait, &irq, &softirq, &steal) != 9){
			continue;
		}
		if(core < 0 || core >= APU_NUM_CORES){
			continue;
		}
		busy[core] = user + nice + system + irq + softirq + steal;
		total[core] = busy[core] + idle + iowait;
		found[core] = 1;
	}
	fclose(stat_file);

	for(int i = 0; i < APU_NUM_CORES; i++){
		if(!found[i]){
			DEBUG_PRINTF_2("Error: cpu%d not found in /proc/stat\r\n", i);
			return -EINVAL;
		}
	}

	int rc = 0;
	if(!st->valid){
		rc = -EAGAIN;
	}
	else{
		for(int i = 0; i < APU_NUM_CORES; i++){
			uint64_t d_total = total[i] - st->total[i];
			uint64_t d_busy = busy[i] - st->busy[i];
			usage[i] = (d_total > 0) ? (100.0f * (float) d_busy / (float) d_total) : 0.0f;
		}
	}
	for(int i = 0; i < APU_NUM_CORES; i++){
		st->busy[i] = busy[i];
		st->total[i] = total[i];
	}
	st->valid = 1;
	return rc;
}
/** @} */
/************************** I2C Devices Functions ******************************/
/** @defgroup i2c I2C Functions
 *  Functions to interact with I2C devices like sensors and other elements that can provide slow control values
 *  @{
 */
/**
 * Initialize every I2C sensor available
 *
 * @param data DPB_I2cSensors type struct which contains every I2C sensor available
 *
 * @return 0 and every I2C sensor initialized.
 */
int init_I2cSensors(struct DPB_I2cSensors *data){

	int rc;
	uint64_t timestamp;

	//Populate SFP I2C device arrays
	for (int i = 0; i < SFP_NUM; i++){

		// First page address
		strcpy(data->dev_sfp_A0[i].filename , sfp_i2c_locations[i]);
		data->dev_sfp_A0[i].addr = 0x50;

		// Second page address
		strcpy(data->dev_sfp_A2[i].filename , sfp_i2c_locations[i]);
		data->dev_sfp_A2[i].addr = 0x51;
	}
	strcpy(data->dev_pcb_temp.filename , "/dev/i2c-2");
	data->dev_pcb_temp.addr = 0x18;

	strcpy(data->dev_som_volt.filename , "/dev/i2c-2");
	data->dev_som_volt.addr = 0x40;
	strcpy(data->dev_sfp0_2_volt.filename , "/dev/i2c-3");
	data->dev_sfp0_2_volt.addr = 0x40;
	strcpy(data->dev_sfp3_5_volt.filename , "/dev/i2c-3");
	data->dev_sfp3_5_volt.addr = 0x41;
	strcpy(data->dev_pll_si5345.filename , "/dev/i2c-4");
	data->dev_pll_si5345.addr = 0x68;

	// PCB Temperature sensor
	sem_post(&alarm_sync);
	rc = init_tempSensor(&data->dev_pcb_temp);
	if (rc) {
		timestamp = timestamp_ms();
		rc = status_alarm_json("DPB","PCB Temperature Sensor I2C Bus Status",99,timestamp,"critical","OFF");
	}

	// INA 3221 voltage and current sensors
	rc = init_voltSensor(&data->dev_sfp0_2_volt);
	if (rc) {
		timestamp = timestamp_ms();
		rc = status_alarm_json("DPB","Voltage-Current Sensor I2C Bus Status",0,timestamp,"critical","OFF");
	}

	rc = init_voltSensor(&data->dev_sfp3_5_volt);
	if (rc) {
		timestamp = timestamp_ms();
		rc = status_alarm_json("DPB","Voltage-Current Sensor I2C Bus Status",1,timestamp,"critical","OFF");
	}
	rc = init_voltSensor(&data->dev_som_volt);
	if (rc) {
		timestamp = timestamp_ms();
		rc = status_alarm_json("DPB","Voltage-Current Sensor I2C Bus Status",2,timestamp,"critical","OFF");
	}
	// SFP I2C buses
	for (int i = 0; i < SFP_NUM; i++){
	rc = init_I2C_SFP(i,data);

	if (rc) {
			timestamp = timestamp_ms();
			rc = status_alarm_json("DPB","SFP I2C Bus Status",i,timestamp,"critical","OFF");
		}
	}

	// PLL Si5345 Initialization
	rc = i2c_start(&data->dev_pll_si5345);
	if (rc) {
		DEBUG_PRINTF_1("Failed to initialize PLL Si5345\r\n");
	}
	// PCB Temperature set temperature limits
		rc = mcp9844_set_limits(data,0,60);
	if (rc) {
		DEBUG_PRINTF_1("Failed to set MCP9844 Upper Limit\r\n");
	}

	rc = mcp9844_set_limits(data,2,80);
	if (rc) {
		DEBUG_PRINTF_1("Failed to set MCP9844 Critical Limit\r\n");
	}
	return 0;
}
/**
 * Stops every I2C Sensors
 *
 * @param data DPB_I2cSensors type struct which contains every I2C sensor available
 *
 * @returns 0.
 */
int stop_I2cSensors(struct DPB_I2cSensors *data){

	i2c_stop(&data->dev_pcb_temp);

	i2c_stop(&data->dev_sfp0_2_volt);
	i2c_stop(&data->dev_sfp3_5_volt);
	i2c_stop(&data->dev_som_volt);
	i2c_stop(&data->dev_pll_si5345);

	for (int i = 0; i < SFP_NUM; i++){
		i2c_stop(&data->dev_sfp_A0[i]);
		i2c_stop(&data->dev_sfp_A2[i]);
	}

	return 0;
}
/** @} */
/************************** Temp.Sensor Functions ******************************/
/** @defgroup temp PCB Temperature sensor functions
 *  Functions to interact with specific configurations of the MCP9844 Temperature Sensor that measures the PCB temperature in the DPB
 *  @{
 */
/**
 * Initialize MCP9844 Temperature Sensor
 *
 * @param dev device to be initialized
 *
 * @return Negative integer if initialization fails.If not, returns 0 and the device initialized
 *
 * @note This also checks via Manufacturer and Device ID that the device is correct
 */
int init_tempSensor (struct I2cDevice *dev) {
	int rc = 0;
	uint8_t manID_buf[2] = {0,0};
	uint8_t manID_reg = MCP9844_MANUF_ID_REG;
	uint8_t devID_buf[2] = {0,0};
	uint8_t devID_reg = MCP9844_DEVICE_ID_REG;

	rc = i2c_start(dev);  //Start I2C device
		if (rc) {
			return rc;
		}
	// Write Manufacturer ID address in register pointer
	rc = i2c_write(dev,&manID_reg,1);
	if(rc < 0)
		return rc;

	// Read MSB and LSB of Manufacturer ID
	rc = i2c_read(dev,manID_buf,2);
	if(rc < 0)
			return rc;
	if(!((manID_buf[0] == 0x00) && (manID_buf[1] == 0x54))){ //Check Manufacturer ID to verify is the right component
		LOG_PRINTF("Manufacturer ID does not match the corresponding device: Temperature Sensor\r\n");
		return -EINVAL;
	}

	// Write Device ID address in register pointer
	rc = i2c_write(dev,&devID_reg,1);
	if(rc < 0)
		return rc;

	// Read MSB and LSB of Device ID
	rc = i2c_read(dev,devID_buf,2);
	if(rc < 0)
			return rc;
	if(!((devID_buf[0] == 0x06) && (devID_buf[1] == 0x01))){//Check Device ID to verify is the right component
			LOG_PRINTF("Device ID does not match the corresponding device: Temperature Sensor\r\n");
			return -EINVAL;
	}
	return 0;

}

/**
 * Reads ambient temperature and stores the value in *res
 *
 * @param data DPB_I2cSensors struct being the corresponding I2C device for the MCP9844 Temperature Sensor
 * @param res where the ambient temperature value is stored
 *
 * @return Negative integer if reading fails.If not, returns 0 and the stored value in *res
 *
 * @note The magnitude conversion depends if the temperature is below 0ºC or above. It also clear flag bits.
 */

int mcp9844_read_temperature(struct DPB_I2cSensors *data,float *res) {
	int rc = 0;
	struct I2cDevice dev = data->dev_pcb_temp;
	uint8_t temp_buf[2] = {0,0};
	uint8_t temp_reg = MCP9844_TEMP_REG;


	// Write temperature address in register pointer
	rc = i2c_write(&dev,&temp_reg,1);
	if(rc < 0)
		return rc;

	// Read MSB and LSB of ambient temperature
	rc = i2c_read(&dev,temp_buf,2);
	if(rc < 0)
			return rc;

	temp_buf[0] = temp_buf[0] & 0x1F;	//Clear Flag bits
	if ((temp_buf[0] & 0x10) == 0x10){//TA 0°C
		temp_buf[0] = temp_buf[0] & 0x0F; //Clear SIGN
		res[0] = (temp_buf[0] * 16 + (float)temp_buf[1] / 16) - 256; //TA 0°C
	}
	else
		res[0] = (temp_buf[0] * 16 + (float)temp_buf[1] / 16); //Temperature = Ambient Temperature (°C)
	return 0;
}
/**
 * Set alarms limits for Temperature
 *
 * @param data DPB_I2cSensors struct being the corresponding I2C device for the MCP9844 Temperature Sensor
 * @param n which limit is modified
 * @param temp_val value of the limit that is to be set
 *
 * @return Negative integer if writing fails or limit chosen is incorrect.
 * @return 0 if everything is okay and modifies the temperature alarm limit
 */
int mcp9844_set_limits(struct DPB_I2cSensors *data,int n, float temp_val) {
	int rc = 0;
	struct I2cDevice dev = data->dev_pcb_temp;
	uint8_t temp_buf[3] = {0,0,0};
	uint8_t temp_reg ;
	uint16_t temp;

	if((temp_val<-40)|(temp_val>125))
		return -EINVAL;

	switch(n){
		case MCP9844_TEMP_UPPER_LIM: //0
			temp_reg = MCP9844_TEMP_UPPER_LIM_REG;
			break;
		case MCP9844_TEMP_LOWER_LIM: //1
			temp_reg = MCP9844_TEMP_LOWER_LIM_REG;
			break;
		case MCP9844_TEMP_CRIT_LIM: //2
			temp_reg = MCP9844_TEMP_CRIT_LIM_REG;
			break;
		default:
			return -EINVAL;
	}
	if(temp_val<0){
		temp_val = -temp_val;
		temp = (short) temp_val/ 0.25;
		temp = temp << 2 ;
		temp = temp & 0x0FFF;
		temp = temp | 0x1000;
	}
	else{
		temp = (short) temp_val/ 0.25;
		temp = temp << 2 ;
		temp = temp & 0x0FFF;
	}

	temp_buf[2] = temp & 0x00FF;
	temp_buf[1] = (temp >> 8) & 0x00FF;
	temp_buf[0] = temp_reg;
	rc = i2c_write(&dev,temp_buf,3);
	if(rc < 0)
		return rc;
	return 0;
}
/**
 * Enables or disables configuration register bits of the MCP9844 Temperature Sensor
 *
 * @param data DPB_I2cSensors struct being the corresponding I2C device for the MCP9844 Temperature Sensor
 * @param bit_ena array which should contain the desired bit value (0 o 1)
 * @param bit_num array which should contain the position of the bit/s that will be modified
 *
 * @return Negative integer if writing fails,array size is mismatching or incorrect value introduced
 * @return 0 if everything is okay and modifies the configuration register
 */
int mcp9844_set_config(struct DPB_I2cSensors *data,uint8_t *bit_ena,uint8_t *bit_num) {
	int rc = 0;
	struct I2cDevice dev = data->dev_pcb_temp;
	uint8_t config_buf[2] = {0,0};
	uint8_t conf_buf[3] = {0,0,0};
	uint8_t config_reg = MCP9844_CONFIG_REG;
	uint8_t array_size = sizeof(bit_num);
	uint16_t mask;
	uint16_t config;
	if(array_size != sizeof(bit_ena))
		return -EINVAL;
	rc = i2c_write(&dev,&config_reg,1);
	if(rc < 0)
		return rc;
	// Read MSB and LSB of config reg
	rc = i2c_read(&dev,config_buf,2);
	if(rc < 0)
			return rc;
	config = (config_buf[0] << 8) + (config_buf[1]);
	for(int i = 0; i<array_size;i++){
		mask = 1;
		mask = mask << bit_num[i];
		if(bit_ena[i] == 0){
			config = config & (~mask);
		}
		else if(bit_ena[i] == 1){
			config = config | mask;
		}
		else{
			return -EINVAL;
		}
	}
	conf_buf[2] = config & 0x00FF;
	conf_buf[1] = (config >> 8) & 0x00FF;
	conf_buf[0] = config_reg;
	rc = i2c_write(&dev,conf_buf,3);
	if(rc < 0)
			return rc;
	return 0;
}

/**
 * Handles MCP9844 Temperature Sensor interruptions
 *
 * @param data DPB_I2cSensors that contains I2C Sensors
 * @param flag_buf contains alarm flags
 *
 * @return 0 and handles interruption depending on the active flags
 */
int mcp9844_interruptions(struct DPB_I2cSensors *data, uint8_t flag_buf){
	uint64_t timestamp;
	float res [1];
	int rc = 0;
	mcp9844_read_temperature(data,res);

	if((flag_buf & 0x80) == 0x80){
		timestamp = timestamp_ms();
		rc = alarm_json("DPB","PCB Temperature","critical", 99, res[0],timestamp,"critical");
	}
	if((flag_buf & 0x40) == 0x40){
		timestamp = timestamp_ms();
		rc = alarm_json("DPB","PCB Temperature","rising", 99, res[0],timestamp,"warning");
	}
	if((flag_buf & 0x20) == 0x20){
		timestamp = timestamp_ms();
		rc = alarm_json("DPB","PCB Temperature","falling", 99, res[0],timestamp,"warning");
	}
	return rc;
}
/**
 * Reads MCP9844 Temperature Sensor alarms flags
 *
 * @param data DPB_I2cSensors struct being the corresponding I2C device for the MCP9844 Temperature Sensor
 *
 * @return  0 and if there is any flag active calls the corresponding function to handle the interruption
 *
 * @note It also clear flag bits.
 */
int mcp9844_read_alarms(struct DPB_I2cSensors *data) {
	int rc = 0;
	struct I2cDevice dev = data->dev_pcb_temp;
	uint8_t alarm_buf[1] = {0};
	uint8_t alarm_reg = MCP9844_TEMP_REG;


	// Write temperature address in register pointer
	rc = i2c_write(&dev,&alarm_reg,1);
	if(rc < 0)
		return rc;

	// Read MSB and LSB of ambient temperature
	rc = i2c_read(&dev,alarm_buf,1);
	if(rc < 0)
			return rc;
	if((alarm_buf[0] & 0xE0) != 0){
		mcp9844_interruptions(data,alarm_buf[0]);
	}
	alarm_buf[0] = alarm_buf[0] & 0x1F;	//Clear Flag bits
	return 0;
}
/** @} */
/************************** SFP Functions ******************************/
/** @defgroup sfp SFP related functions
 *  Each SFP has an EEPROM memory that can be accessed through I2C. These functions provide several functions to read every relevant slow control variable from this EEPROM
 *  @{
 */
/**
 * Initialize SFP EEPROM all pages
 *
 * @param n	Number of SFP (from 0 to 5)
 * @param dev I2C Sensors struct with all SFP information
 *
 * @return Negative integer if initialization fails.If not, returns 0 and the SFP is initialized as I2C device
 *
 */
int init_I2C_SFP(int n, struct DPB_I2cSensors *data){
	// Check SFP powered on
	int rc = 0;
	// In case it is powered on, initialize it
		rc = init_SFP_A0(&data->dev_sfp_A0[n]);
		if (rc) {
			sfp_connected[n] = 0;
			return rc;
		}
		else{
			rc = init_SFP_A2(&data->dev_sfp_A2[n]);
			if (rc) {
				sfp_connected[n] = 0;
				return rc;
			}
			else{
				sfp_connected[n]= 1;
				return 0;
			}
		}
	return 0;
}

/**
 * Checks if the SFPs are still connected by checking the I2C bus
 *
 * @param data I2C Sensors struct with all SFP information
 *
 * @return Negative integer if initialization fails.If not, returns 0 and the SFP is initialized as I2C device
 *
 */
int check_sfp_presence(struct DPB_I2cSensors *data){
	// Check SFP i2C buses in all of them
	sem_wait(&sem_sfp_switch);
	sem_wait(&i2c_sync); 
	int rc_check = 0;
	int rc_status = 0;
	struct I2cDevice dev;
	uint64_t timestamp = timestamp_ms();
	for(int i = 0; i < SFP_NUM; i++){
		// Check if SFP is powered on
		if(sfp_switch_on[i] == 0){
			continue;
		}
		dev = data->dev_sfp_A0[i];
		rc_check = checksum_check(&dev, SFP_PHYS_DEV,63);
		if(rc_check && sfp_connected[i]){
			LOG_PRINTF("Hotplug event: SFP %d DISCONNECTED:\n",i);
			sfp_connected[i] = 0;
			rc_status = status_alarm_json("DPB","SFP I2C Bus Status",i,timestamp,"critical","OFF");
		}
		else if(!rc_check && !sfp_connected[i]){
			LOG_PRINTF("Hotplug event: SFP %d has been detected:\n",i);
			sfp_connected[i] = 1;
			rc_status = status_alarm_json("DPB","SFP I2C Bus Status",i,timestamp,"info","ON");
		}
		// Reset I2C mux to avoid stuck bus
		write_GPIO(I2C_MUX_RESET,1);
		usleep(100);
		write_GPIO(I2C_MUX_RESET,0);
	}
	// Reset I2C mux to avoid stuck bus
	write_GPIO(I2C_MUX_RESET,1);
	usleep(100);
	write_GPIO(I2C_MUX_RESET,0);
	sem_post(&i2c_sync);
	sem_post(&sem_sfp_switch);
	return 0;
}

/**
 * Initialize SFP EEPROM page 1 as an I2C device
 *
 * @param dev I2CDevice of the SFP of which EEPROM is to be initialized
 *
 * @return Negative integer if initialization fails.If not, returns 0 and the EEPROM page initialized as I2C device
 *
 * @note This also checks via Physical device, SFP function  and the checksum registers that the device is correct and the EEPROM is working properly.
 */
int init_SFP_A0(struct I2cDevice *dev) {
	int rc = 0;
	uint8_t SFPphys_reg = SFP_PHYS_DEV;
	uint8_t SFPphys_buf[2] = {0,0};

	rc = i2c_start(dev); //Start I2C device
		if (rc) {
			return rc;
		}
	//Read SFP Physical device register
	rc = i2c_readn_reg(dev,SFPphys_reg,&SFPphys_buf[0],1);
		if(rc < 0)
			return rc;

	//Read SFP function register
	SFPphys_reg = SFP_FUNCT;
	rc = i2c_readn_reg(dev,SFPphys_reg,&SFPphys_buf[1],1);
	if(rc < 0)
			return rc;
	if(!((SFPphys_buf[0] == 0x03) && (SFPphys_buf[1] == 0x04))){ //Check Physical device and function to verify is the right component
			LOG_PRINTF("Device ID does not match the corresponding device: SFP-Avago\r\n");
			return -EINVAL;
	}
	rc = checksum_check(dev, SFP_PHYS_DEV,63); //Check checksum register to verify is the right component and the EEPROM is working correctly
	if(rc < 0)
				return rc;
	rc = checksum_check(dev, SFP_CHECKSUM2_A0,31);//Check checksum register to verify is the right component and the EEPROM is working correctly
	if(rc < 0)
				return rc;
	return 0;

}
/**
 * Initialize SFP EEPROM page 2 as an I2C device
 *
 * @param dev I2cDevice of the SFP of which EEPROM is to be initialized
 *
 * @return Negative integer if initialization fails.If not, returns 0 and the EEPROM page initialized as I2C device
 *
 * @note This also checks via the checksum register that the EEPROM is working properly.
 */
int init_SFP_A2(struct I2cDevice *dev) {
	int rc = 0;

	rc = i2c_start(dev);
		if (rc) {
			return rc;
		}
	rc = checksum_check(dev,SFP_MSB_HTEMP_ALARM_REG,95);//Check checksum register to verify is the right component and the EEPROM is working correctly
	if(rc < 0)
				return rc;
	return 0;

}
/**
 *Compares expected SFP checksum to its current value
 *
 * @param  dev I2cDevice of the SFP of which the checksum is to be checked
 * @param ini_reg Register where the checksum count starts
 * @param size number of registers summed for the checksum
 *
 * @return Negative integer if checksum is incorrect, and 0 if it is correct
 */
int checksum_check(struct I2cDevice *dev,uint8_t ini_reg, int size){
	int rc = 0;
	uint32_t sum = 0;
	uint8_t byte_buf[size+1] ;

	rc = i2c_readn_reg(dev,ini_reg,byte_buf,1);  //Read every register from ini_reg to ini_reg+size-1
			if(rc < 0)
				return rc;

	for(int n=1;n<(size+1);n++){
	ini_reg++;
	rc = i2c_readn_reg(dev,ini_reg,&byte_buf[n],1);
		if(rc < 0)
			return rc;
	}

	for(int i=0;i<size;i++){
		sum += byte_buf[i];  //Sum every register read in order to obtain the checksum
		DEBUG_PRINTF_2("Sum: %u \nbyte added: %hhu\n",sum,byte_buf[i]);
	}
	uint8_t calc_checksum = (sum & 0xFF); //Only taking the 8 LSB of the checksum as the checksum register is only 8 bits
	uint8_t checksum_val = byte_buf[size];
	DEBUG_PRINTF_2("Checksum calc: %hhu \n Checksum_val: %hhu \n",calc_checksum, checksum_val);
	if (checksum_val != calc_checksum){ //Check the obtained checksum equals the device checksum register
		LOG_PRINTF("Checksum value does not match the expected value \r\n");
		return -EHWPOISON;
	}
	return 0;
}

/**
 * Reads SFP temperature and stores the value in *res
 *
 * @param data: struct DPB_I2cSensors containing I2C devices
 * @param n indicate from which of the 6 SFP is going to be read
 * @param res where the magnitude value is stored
 *
 * @return Negative integer if reading fails.If not, returns 0 and the stored value in *res
 *
 * @note The magnitude conversion is based on the datasheet.
 */
int sfp_avago_read_temperature(struct DPB_I2cSensors *data,int n, float *res) {
	int rc = 0;
	uint8_t temp_buf[2] = {0,0};
	uint8_t temp_reg = SFP_MSB_TEMP_REG;

	struct I2cDevice dev;

	if(sfp_connected[n]){
		dev = data->dev_sfp_A2[n];
	}
	else{
		return -EINVAL;
	}

	// Read MSB of SFP temperature
	rc = i2c_readn_reg(&dev,temp_reg,temp_buf,1);
	if(rc < 0)
		return rc;

	// Read LSB of SFP temperature
	temp_reg = SFP_LSB_TEMP_REG;
	rc = i2c_readn_reg(&dev,temp_reg,&temp_buf[1],1);
	if(rc < 0)
		return rc;

	res [0] = (float) ((int) (temp_buf[0] << 8)  + temp_buf[1]) / 256;
	return 0;
}
/**
 * Reads SFP voltage supply and stores the value in *res
 *
 * @param data DPB_I2cSensors struct containing I2C devices
 * @param n indicate from which of the 6 SFP is going to be read
 * @param res where the magnitude value is stored
 *
 * @return Negative integer if reading fails.If not, returns 0 and the stored value in *res
 *
 * @note The magnitude conversion is based on the datasheet.
 */
int sfp_avago_read_voltage(struct DPB_I2cSensors *data,int n, float *res) {
	int rc = 0;
	uint8_t voltage_buf[2] = {0,0};
	uint8_t voltage_reg = SFP_MSB_VCC_REG;

	struct I2cDevice dev;

	if(sfp_connected[n]){
		dev = data->dev_sfp_A2[n];
	}
	else{
		return -EINVAL;
	}

	// Read MSB of SFP VCC
	rc = i2c_readn_reg(&dev,voltage_reg,voltage_buf,1);
	if(rc < 0)
		return rc;

	// Read LSB of SFP VCC
	voltage_reg = SFP_LSB_VCC_REG;
	rc = i2c_readn_reg(&dev,voltage_reg,&voltage_buf[1],1);
	if(rc < 0)
		return rc;

	res [0] = (float) ((uint16_t) (voltage_buf[0] << 8)  + voltage_buf[1]) * 1e-4;
	return 0;
}
/**
 * Reads SFP laser bias current and stores the value in *res
 *
 * @param data: DPB_I2cSensors struct containing I2C devices
 * @param n indicate from which of the 6 SFP is going to be read
 * @param res where the magnitude value is stored
 *
 * @return Negative integer if reading fails.If not, returns 0 and the stored value in *res
 *
 * @note The magnitude conversion is based on the datasheet.
 */
int sfp_avago_read_lbias_current(struct DPB_I2cSensors *data,int n, float *res) {
	int rc = 0;
	uint8_t current_buf[2] = {0,0};
	uint8_t current_reg = SFP_MSB_TXBIAS_REG;

	struct I2cDevice dev;

if(sfp_connected[n]){
		dev = data->dev_sfp_A2[n];
	}
	else{
		return -EINVAL;
	}
	// Read MSB of SFP Laser Bias Current
	rc = i2c_readn_reg(&dev,current_reg,current_buf,1);
	if(rc < 0)
		return rc;

	// Read LSB of SFP Laser Bias Current
	current_reg = SFP_LSB_TXBIAS_REG;
	rc = i2c_readn_reg(&dev,current_reg,&current_buf[1],1);
	if(rc < 0)
		return rc;

	res[0] = (float) ((uint16_t) (current_buf[0] << 8)  + current_buf[1]) * 2e-6;
	return 0;
}
/**
 * Reads SFP average transmitted optical power and stores the value in *res
 *
 * @param data DPB_I2cSensors containing I2C devices
 * @param n indicate from which of the 6 SFP is going to be read
 * @param res where the magnitude value is stored
 *
 * @return Negative integer if reading fails.If not, returns 0 and the stored value in *res
 *
 * @note The magnitude conversion is based on the datasheet.
 */
int sfp_avago_read_tx_av_optical_pwr(struct DPB_I2cSensors *data,int n, float *res) {
	int rc = 0;
	uint8_t power_buf[2] = {0,0};
	uint8_t power_reg = SFP_MSB_TXPWR_REG;

	struct I2cDevice dev;

if(sfp_connected[n]){
		dev = data->dev_sfp_A2[n];
	}
	else{
		return -EINVAL;
	}

	// Read MSB of SFP Laser Bias Current
	rc = i2c_readn_reg(&dev,power_reg,power_buf,1);
	if(rc < 0)
		return rc;

	// Read LSB of SFP Laser Bias Current
	power_reg = SFP_LSB_TXPWR_REG;
	rc = i2c_readn_reg(&dev,power_reg,&power_buf[1],1);
	if(rc < 0)
		return rc;

	res[0] = (float) ((uint16_t) (power_buf[0] << 8)  + power_buf[1]) * 1e-7;
	return 0;
}
/**
 * Reads SFP average received optical power and stores the value in *res
 *
 * @param data DPB_I2cSensors containing I2C devices
 * @param n indicate from which of the 6 SFP is going to be read,
 * @param res where the magnitude value is stored
 *
 * @return Negative integer if reading fails.If not, returns 0 and the stored value in *res
 *
 * @note The magnitude conversion is based on the datasheet.
 */
int sfp_avago_read_rx_av_optical_pwr(struct DPB_I2cSensors *data,int n, float *res) {
	int rc = 0;
	uint8_t power_buf[2] = {0,0};
	uint8_t power_reg = SFP_MSB_RXPWR_REG;

	struct I2cDevice dev;

if(sfp_connected[n]){
		dev = data->dev_sfp_A2[n];
	}
	else{
		return -EINVAL;
	}

	// Read MSB of SFP Laser Bias Current
	rc = i2c_readn_reg(&dev,power_reg,power_buf,1);
	if(rc < 0)
		return rc;

	// Read LSB of SFP Laser Bias Current
	power_reg = SFP_LSB_RXPWR_REG;
	rc = i2c_readn_reg(&dev,power_reg,&power_buf[1],1);
	if(rc < 0)
		return rc;

	res[0] = (float) ((uint16_t) (power_buf[0] << 8)  + power_buf[1]) * 1e-7;
	return 0;
}

/**
 * HReads SFP current RX_LOS and TX_FAULT status
 *
 * @param data DPB_I2cSensors containing I2C devices
 * @param n indicate from which of the 6 SFP is dealing with
 * @param res stores the current RX_LOS and TX_FAULT status
 *
 * @return 0 if reads properly and stores 0 or 1 depending on the current states (1 if status asserted, 0 if not)
 */
int sfp_avago_read_status(struct DPB_I2cSensors *data,int n,uint8_t *res) {
	int rc = 0;
	uint8_t status_buf[1] = {0};
	uint8_t status_reg = SFP_STAT_REG;

	struct I2cDevice dev;

if(sfp_connected[n]){
		dev = data->dev_sfp_A2[n];
	}
	else{
		return -EINVAL;
	}

	// Read status bit register
	rc = i2c_readn_reg(&dev,status_reg,status_buf,1);
	if(rc < 0)
		return rc;
	//Set RX_LOS Status Flag
	if(status_buf[0] & 0x02)
		res[0] = 1;
	else
		res[0] = 0;
	//Set TX_FAULT Status flag
	if(status_buf[0] & 0x04)
		res[1] = 1;
	else
		res[1] = 0;
	return 0;

}
/**
 * Handles SFP status interruptions
 *
 * @param status bitfields with SFP different status bits
 * @param n indicate from which of the 6 SFP is dealing with
 *
 * @return 0 and handles interruption depending on the active status flags
 */
int sfp_avago_status_interruptions(uint8_t status, int n){
	uint64_t timestamp;
	int rc = 0;

	if(((status & 0x02) != 0) & ((status_mask[n] & 0x02) == 0)){
		timestamp = timestamp_ms();
		rc = status_alarm_json("DPB","SFP RX_LOS Status",n,timestamp,"critical","ON");
		status_mask[n] |= 0x02;
	}
	if(((status & 0x04) != 0) & ((status_mask[n] & 0x04) == 0)){
		timestamp = timestamp_ms();
		rc = status_alarm_json("DPB","SFP TX_FAULT Status", n,timestamp,"critical","ON");
		status_mask[n] |= 0x04;
	}
	return rc;
}
/**
 * Handles SFP alarm interruptions
 *
 * @param data DPB_I2cSensors that contains I2C Sensors
 * @param flags contains alarms flags
 * @param n indicate from which of the 6 SFP is dealing with
 *
 * @return 0 and handles interruption depending on the active alarms flags
 */
int sfp_avago_alarms_interruptions(struct DPB_I2cSensors *data,uint16_t flags, int n){
	uint64_t timestamp;
	float res [1];
	int rc = 0;

	if(((flags & 0x0080) == 0x0080)&((alarms_mask[n]&0x0080)==0)){
		timestamp = timestamp_ms();
		sfp_avago_read_rx_av_optical_pwr(data,n,res);
		rc = alarm_json("DPB","SFP RX Power","rising", n, res[0],timestamp,"warning");
		alarms_mask[n] |= 0x0080;
	}
	if(((flags & 0x0040) == 0x0040)&((alarms_mask[n]&0x0040)==0)){
		timestamp = timestamp_ms();
		sfp_avago_read_rx_av_optical_pwr(data,n,res);
		rc = alarm_json("DPB","SFP RX Power","falling", n, res[0],timestamp,"warning");
		alarms_mask[n] |= 0x0040;
	}
	if(((flags & 0x0200) == 0x0200)&((alarms_mask[n]&0x0200)==0)){
		timestamp = timestamp_ms();
		sfp_avago_read_tx_av_optical_pwr(data,n,res);
		rc = alarm_json("DPB","SFP TX Power","rising", n, res[0],timestamp,"warning");
		alarms_mask[n] |= 0x0200;
	}
	if(((flags & 0x0100) == 0x0100)&((alarms_mask[n]&0x0100)==0)){
		timestamp = timestamp_ms();
		sfp_avago_read_tx_av_optical_pwr(data,n,res);
		rc = alarm_json("DPB","SFP TX Power","falling", n, res[0],timestamp,"warning");
		alarms_mask[n] |= 0x0100;
	}
	if(((flags & 0x0800) == 0x0800)&((alarms_mask[n]&0x0800)==0)){
		timestamp = timestamp_ms();
		sfp_avago_read_lbias_current(data,n,res);
		rc = alarm_json("DPB","SFP Laser Bias Current","rising", n, res[0],timestamp,"warning");
		alarms_mask[n] |= 0x0800;
	}
	if(((flags & 0x0400) == 0x0400)&((alarms_mask[n]&0x0400)==0)){
		timestamp = timestamp_ms();
		sfp_avago_read_lbias_current(data,n,res);
		rc = alarm_json("DPB","SFP Laser Bias Current","falling", n, res[0],timestamp,"warning");
		alarms_mask[n] |= 0x0400;
	}
	if(((flags & 0x2000) == 0x2000)&((alarms_mask[n]&0x2000)==0)){
		timestamp = timestamp_ms();
		sfp_avago_read_voltage(data,n,res);
		rc = alarm_json("DPB","SFP Voltage Monitor","rising", n, res[0],timestamp,"warning");
		alarms_mask[n] |= 0x2000;
	}
	if(((flags & 0x1000) == 0x1000)&((alarms_mask[n]&0x1000)==0)){
		timestamp = timestamp_ms();
		sfp_avago_read_voltage(data,n,res);
		rc = alarm_json("DPB","SFP Voltage Monitor","falling", n, res[0],timestamp,"warning");
		alarms_mask[n] |= 0x1000;
	}
	if(((flags & 0x8000) == 0x8000)&((alarms_mask[n]&0x8000)==0)){
		timestamp = timestamp_ms();
		sfp_avago_read_temperature(data,n,res);
		rc = alarm_json("DPB","SFP Temperature","rising", n, res[0],timestamp,"warning");
		alarms_mask[n] |= 0x8000;
	}
	if(((flags & 0x4000) == 0x4000)&((alarms_mask[n]&0x4000)==0)){
		timestamp = timestamp_ms();
		sfp_avago_read_temperature(data,n,res);
		rc = alarm_json("DPB","SFP Temperature","falling", n, res[0],timestamp,"warning");
		alarms_mask[n] |= 0x4000;
	}

	return rc;
}
/**
 * Reads SFP status and alarms flags
 *
 * @param data DPB_I2cSensors being the corresponding I2C device for the SFP EEPROM page 2
 * @param n indicate from which of the 6 SFP is going to be read
 *
 * @return  0 and if there is any flag active calls the corresponding function to handle the interruption.
 */
int sfp_avago_read_alarms(struct DPB_I2cSensors *data,int n) {
	int rc = 0;
	uint8_t flag_buf[2] = {0,0};
	uint8_t status_buf[1] = {0};
	uint8_t status_reg = SFP_STAT_REG;
	uint8_t flag_reg = SFP_FLG1_REG;

	struct I2cDevice dev;

	if(sfp_connected[n]){
		dev = data->dev_sfp_A2[n];
	}
	else{
		return 0; // If SFP is not connected, do not read alarms
	}

	if((n==1 && eths_shutdown[0]) || (n==0 && eths_shutdown[1])) { //SFP0 is backup link, SFP1 is main link
		return 0; // If ethernet is powered off, do not read alarms
	}

	// Read status bit register
	rc = i2c_readn_reg(&dev,status_reg,status_buf,1);
	if(rc < 0)
		return rc;


	// Read flag bit register 1
	rc = i2c_readn_reg(&dev,flag_reg,flag_buf,1);
	if(rc < 0)
		return rc;

	// Read flag bit register 2
	flag_reg = SFP_FLG2_REG;
	rc = i2c_readn_reg(&dev,flag_reg,&flag_buf[1],1);
	if(rc < 0)
		return rc;

	uint16_t flags =  ((uint16_t) (flag_buf[0] << 8)  + flag_buf[1]);

	if((status_buf[0] & 0x06) != 0){
		sfp_avago_status_interruptions(status_buf[0],n);
	}
	else{
		status_mask[n] = 0;
	}
	if((flags & 0xFFC0) != 0){
		sfp_avago_alarms_interruptions(data,flags,n);
	}
	else{
		alarms_mask[n] = 0;
	}
	return 0;
}
/** @} */
/************************** Volt. and Curr. Sensor Functions ******************************/
/** @defgroup inavolt INA3221 Voltage and Current Sensors
 *  DPB has voltage and current sensors that perform 4-terminal measurements in several voltage rails.
 *  The sensors employed are INA3221, a 3 channel voltage and current sensor. These functions are in charge of
 *  every operation that can be done with these sensors
 *  @{
 */

/**
 * Initialize INA3221 Voltage and Current Sensor
 *
 * @param dev I2cDevice containing device to be initialized
 *
 * @return Negative integer if initialization fails.If not, returns 0 and the device initialized
 *
 * @note This also checks via Manufacturer and Device ID that the device is correct
 */
int init_voltSensor (struct I2cDevice *dev) {
	int rc = 0;
	uint8_t manID_buf[2] = {0,0};
	uint8_t manID_reg = INA3221_MANUF_ID_REG;
	uint8_t devID_buf[2] = {0,0};
	uint8_t devID_reg = INA3221_DIE_ID_REG;
	rc = i2c_start(dev); //Start I2C device
		if (rc) {
			DEBUG_PRINTF_1("Error initialising voltage sensor \n");
			return rc;
		}
	// Write Manufacturer ID address in register pointer
	rc = i2c_write(dev,&manID_reg,1);
	if(rc < 0)
		return rc;

	// Read MSB and LSB of Manufacturer ID
	rc = i2c_read(dev,manID_buf,2);
	if(rc < 0){
			DEBUG_PRINTF_1("Error reding volt sensor\n");
			return rc;
	}
	if(!((manID_buf[0] == 0x54) && (manID_buf[1] == 0x49))){ //Check Manufacturer ID to verify is the right component
		LOG_PRINTF("Manufacturer ID does not match the corresponding device: Voltage Sensor\r\n");
		return -EINVAL;
	}

	// Write Device ID address in register pointer
	rc = i2c_write(dev,&devID_reg,1);
	if(rc < 0)
		return rc;

	// Read MSB and LSB of Device ID
	rc = i2c_read(dev,devID_buf,2);
	if(rc < 0)
			return rc;
	if(!((devID_buf[0] == 0x32) && (devID_buf[1] == 0x20))){ //Check Device ID to verify is the right component
			LOG_PRINTF("Device ID does not match the corresponding device: Voltage Sensor\r\n");
			return -EINVAL;
	}
	return 0;

}

/**
 * Reads INA3221 Voltage and Current Sensor bus voltage from each of its 3 channels and stores the values in *res
 *
 * @param data DPB_I2cSensors struct being the corresponding I2C device INA3221 Voltage and Current Sensor
 * @param n indicate from which of the 3 INA3221 is going to be read,float *res where the voltage values are stored
 * @param res storage of collected data
 *
 * @return Negative integer if reading fails.If not, returns 0 and the stored values in *res
 *
 * @note The magnitude conversion is based on the datasheet.
 */
int ina3221_get_voltage(struct DPB_I2cSensors *data,int n, float *res){
	int rc = 0;
	uint8_t voltage_buf[2] = {0,0};
	uint8_t voltage_reg = INA3221_BUS_VOLTAGE_1_REG;
	struct I2cDevice dev;

	switch(n){
		case DEV_SFP0_2_VOLT:
			dev = data->dev_sfp0_2_volt;
		break;
		case DEV_SFP3_5_VOLT:
			dev = data->dev_sfp3_5_volt;
		break;
		case DEV_SOM_VOLT:
			dev = data->dev_som_volt;
		break;
		default:
			return -EINVAL;
		break;
	}
	for (int i=0;i<3;i++){
		if(i)
			voltage_reg = voltage_reg + 2;
		// Write bus voltage channel 1 address in register pointer
		rc = i2c_write(&dev,&voltage_reg,1);
		if(rc < 0)
			return rc;

	// Read MSB and LSB of voltage
		rc = i2c_read(&dev,voltage_buf,2);
		if(rc < 0)
			return rc;

		int voltage_int = (int)(voltage_buf[0] << 8) + (voltage_buf[1]);
		voltage_int = voltage_int / 8;
		res[i] = voltage_int * 8e-3;
	}
	return 0;
}
/**
 * Reads INA3221 Voltage and Current Sensor shunt voltage from a resistor in each of its 3 channels,
 * obtains the current dividing the voltage by the resistor value and stores the current values in *res
 *
 * @param  data DPB_I2cSensors struct being the corresponding I2C device INA3221 Voltage and Current Sensor
 * @param n indicate from which of the 3 INA3221 is going to be read,float *res where the current values are stored
 * @param res storage of collected data
 *
 * @return Negative integer if reading fails.If not, returns 0 and the stored values in *res
 *
 * @note The magnitude conversion is based on the datasheet and the resistor value is 0.05 Ohm.
 */
int ina3221_get_current(struct DPB_I2cSensors *data,int n, float *res){
	int rc = 0;
	uint8_t voltage_buf[2] = {0,0};
	uint8_t voltage_reg = INA3221_SHUNT_VOLTAGE_1_REG;
	struct I2cDevice dev;

	switch(n){
		case DEV_SFP0_2_VOLT:
				dev = data->dev_sfp0_2_volt;
		break;
		case DEV_SFP3_5_VOLT:
				dev = data->dev_sfp3_5_volt;
		break;
		case DEV_SOM_VOLT:
				dev = data->dev_som_volt;
		break;
		default:
			return -EINVAL;
		break;
		}
	for (int i=0;i<3;i++){
		if(i)
		voltage_reg = voltage_reg + 2;
		// Write shunt voltage channel 1 address in register pointer
		rc = i2c_write(&dev,&voltage_reg,1);
		if(rc < 0)
			return rc;

		// Read MSB and LSB of voltage
		rc = i2c_read(&dev,voltage_buf,2);
		if(rc < 0)
			return rc;

		int voltage_int = (int)(voltage_buf[0] << 8) + (voltage_buf[1]);
		voltage_int = voltage_int / 8;
		res[i] = (voltage_int * 40e-6) / 0.05 ;
		}
	return 0;
}
/**
 * Handles INA3221 Voltage and Current Sensor critical alarm interruptions
 *
 * @param data DPB_I2cSensors struct being the corresponding I2C device INA3221 Voltage and Current Sensor
 * @param mask contains critical alarm flags
 * @param n indicate from which of the 3 INA3221 is dealing with
 *
 * @return 0 and handles interruption depending on the active alarms flags
 */
int ina3221_critical_interruptions(struct DPB_I2cSensors *data,uint16_t mask, int n){
	uint64_t timestamp;
	float res[3];
	ina3221_get_current(data,n,res);
	int k = 0;
	int rc = 0;
	if (n == 1)
		k = 3;

	if((mask & 0x0080) == 0x0080){
		timestamp = timestamp_ms();
		if(n == 2)
			rc = alarm_json("DPB","Current Monitor (+12V)","rising", 99, res[2],timestamp,"critical");
		else
			rc = alarm_json("DPB","SFP Current Monitor","rising", k+2, res[2],timestamp,"critical");		}
	if((mask & 0x0100) == 0x0100){
		timestamp = timestamp_ms();
		if(n == 2)
			rc = alarm_json("DPB","Current Monitor (+3.3V)","rising", 99, res[2],timestamp,"critical");
		else
			rc = alarm_json("DPB","SFP Current Monitor","rising", k+2, res[2],timestamp,"critical");	}
	if((mask & 0x0200) == 0x0200){
		timestamp = timestamp_ms();
		if(n == 2)
			rc = alarm_json("DPB","Current Monitor (+1.8V)","rising", 99, res[2],timestamp,"critical");
		else
			rc = alarm_json("DPB","SFP Current Monitor","rising", k+2, res[2],timestamp,"critical");	}
	return rc;
}
/**
 * Handles INA3221 Voltage and Current Sensor warning alarm interruptions
 *
 * @param  data DPB_I2cSensors struct being the corresponding I2C device INA3221 Voltage and Current Sensor
 * @param  mask contains warning alarm flags
 * @param n indicate from which of the 3 INA3221 is dealing with
 *
 * @return 0 and handles interruption depending on the active alarms flags
 */
int ina3221_warning_interruptions(struct DPB_I2cSensors *data,uint16_t mask, int n){

	uint64_t timestamp;
	float res[3];
	ina3221_get_current(data,n,res);
	int k = 0;
	int rc = 0;
	if (n == 1) //Number of INA3221
		k = 3;

	if((mask & 0x0008) == 0x0008){
		timestamp = timestamp_ms();
		if(n == 2)
			rc = alarm_json("DPB","Current Monitor (+12V)","rising", 99, res[0],timestamp,"warning");
		else
			rc = alarm_json("DPB","SFP Current Monitor","rising", k, res[0],timestamp,"warning");	}
	if((mask & 0x0010) == 0x0010){
		timestamp = timestamp_ms();
		if(n == 2)
			rc = alarm_json("DPB","Current Monitor (+3.3V)","rising", 99, res[1],timestamp,"warning");
		else
			rc = alarm_json("DPB","SFP Current Monitor","rising", k+1, res[1],timestamp,"warning");	}
	if((mask & 0x0020) == 0x0020){
		timestamp = timestamp_ms();
		if(n == 2)
			rc = alarm_json("DPB","Current Monitor (+1.8V)","rising", 99, res[2],timestamp,"warning");
		else
			rc = alarm_json("DPB","SFP Current Monitor","rising", k+2, res[2],timestamp,"warning");	}
	return rc;
}
/**
 * Reads INA3221 Voltage and Current Sensor warning and critical alarms flags
 *
 * @param data DPB_I2cSensors struct being the corresponding I2C device for the INA3221 Voltage and Current Sensor
 * @param n indicate from which of the 3 INA3221 is going to be read
 *
 * @return  0 and if there is any flag active calls the corresponding function to handle the interruption.
 */
int ina3221_read_alarms(struct DPB_I2cSensors *data,int n){
	int rc = 0;
	uint8_t mask_buf[2] = {0,0};
	uint8_t mask_reg = INA3221_MASK_ENA_REG;
	struct I2cDevice dev;

	switch(n){
		case DEV_SFP0_2_VOLT:
			dev = data->dev_sfp0_2_volt;
		break;
		case DEV_SFP3_5_VOLT:
			dev = data->dev_sfp3_5_volt;
		break;
		case DEV_SOM_VOLT:
			dev = data->dev_som_volt;
		break;
		default:
			return -EINVAL;
		break;
		}
	// Write alarms address in register pointer
	rc = i2c_write(&dev,&mask_reg,1);
	if(rc < 0)
		return rc;

	// Read MSB and LSB of voltage
	rc = i2c_read(&dev,mask_buf,2);
	if(rc < 0)
		return rc;

	uint16_t mask_int = (uint16_t)(mask_buf[0] << 8) + (mask_buf[1]);
	if((mask_int & 0x0380)!= 0){
		ina3221_critical_interruptions(data,mask_int,n);
	}
	else if((mask_int & 0x0038)!= 0){
		ina3221_warning_interruptions(data,mask_int,n);
	}

	return 0;
}
/**
 * Set current alarms limits for INA3221 (warning or critical)
 *
 * @param data DPB_I2cSensors struct being the corresponding I2C device for the MCP9844 Temperature Sensor
 * @param n which of the 3 INA3221 is being dealt with
 * @param ch which of the 3 INA3221 channels is being dealt with
 * @param alarm_type indicates if the limit to be modifies is for a critical alarm or warning alarm
 * @param curr current value which will be the new limit
 *
 * @return Negative integer if writing fails or any parameter is incorrect.
 * @return 0 if everything is okay and modifies the current alarm limit (as shunt voltage limit)
 */
int ina3221_set_limits(struct DPB_I2cSensors *data,int n,int ch,int alarm_type ,float curr) {
	int rc = 0;
	uint8_t volt_buf[3] = {0,0,0};
	uint8_t volt_reg ;
	uint16_t volt_lim;
	struct I2cDevice dev;

	if(curr >= 3.2 || curr <= -3.2) //INA3221 current limits are between -3.2A and 3.2A
		return EINVAL;
	switch(n){
		case DEV_SFP0_2_VOLT:
			dev = data->dev_sfp0_2_volt;
		break;
		case DEV_SFP3_5_VOLT:
			dev = data->dev_sfp3_5_volt;
		break;
		case DEV_SOM_VOLT:
			dev = data->dev_som_volt;
		break;
		default:
			return -EINVAL;
		break;
		}
	switch(ch){
		case INA3221_CH1:
			volt_reg = (alarm_type)?INA3221_SHUNT_VOLTAGE_WARN1_REG:INA3221_SHUNT_VOLTAGE_CRIT1_REG;
		break;
		case INA3221_CH2:
			volt_reg = (alarm_type)?INA3221_SHUNT_VOLTAGE_WARN2_REG:INA3221_SHUNT_VOLTAGE_CRIT2_REG;
		break;
		case INA3221_CH3:
			volt_reg = (alarm_type)?INA3221_SHUNT_VOLTAGE_WARN3_REG:INA3221_SHUNT_VOLTAGE_CRIT3_REG;
		break;
		default:
			return -EINVAL;
		break;
		}
	if(curr < 0){
		curr = -curr;
		volt_lim = (curr * 0.05 * 1e6)/40; //0.05 = Resistor value
		volt_lim = volt_lim << 3 ;
		volt_lim = (~volt_lim)+1;
		volt_lim = volt_lim | 0x8000;
	}
	else{
		volt_lim = (curr * 0.05 * 1e6)/40; //0.05 = Resistor value
		volt_lim = volt_lim << 3 ;
	}
	volt_buf[2] = volt_lim & 0x00FF;
	volt_buf[1] = (volt_lim >> 8) & 0x00FF;
	volt_buf[0] = volt_reg;
	rc = i2c_write(&dev,volt_buf,3);
	if(rc < 0)
		return rc;
	return 0;
}
/**
 * Enables or disables configuration register bits of the INA3221 Voltage Sensor
 *
 * @param data DPB_I2cSensors struct being the corresponding I2C device for the INA3221 Voltage Sensor
 * @param bit_ena array which should contain the desired bit value (0 o 1)
 * @param bit_num array which should contain the position of the bit/s that will be modified
 * @param n which of the 3 INA3221 is being dealt with
 *
 * @return Negative integer if writing fails,array size is mismatching or incorrect value introduced
 * @return 0 if everything is okay and modifies the configuration register
 */
int ina3221_set_config(struct DPB_I2cSensors *data,uint8_t *bit_ena,uint8_t *bit_num, int n) {
	int rc = 0;
	uint8_t config_buf[2] = {0,0};
	uint8_t conf_buf[3] = {0,0,0};
	uint8_t config_reg = INA3221_CONFIG_REG;
	uint8_t array_size = sizeof(bit_num);
	uint16_t mask;
	uint16_t config;
	struct I2cDevice dev;

	if(array_size != sizeof(bit_ena))
		return -EINVAL;
	switch(n){
		case DEV_SFP0_2_VOLT:
			dev = data->dev_sfp0_2_volt;
		break;
		case DEV_SFP3_5_VOLT:
			dev = data->dev_sfp3_5_volt;
		break;
		case DEV_SOM_VOLT:
			dev = data->dev_som_volt;
		break;
		default:
			return -EINVAL;
		break;
		}
	rc = i2c_write(&dev,&config_reg,1);
	if(rc < 0)
		return rc;
	// Read MSB and LSB of config reg
	rc = i2c_read(&dev,config_buf,2);
	if(rc < 0)
			return rc;
	config = (config_buf[0] << 8) + (config_buf[1]);
	for(int i = 0; i<array_size;i++){
		mask = 1;
		mask = mask << bit_num[i];
		if(bit_ena[i] == 0){
			config = config & (~mask);
		}
		else if(bit_ena[i] == 1){
			config = config | mask;
		}
		else{
			return -EINVAL;
		}
	}
	conf_buf[2] = config & 0x00FF;
	conf_buf[1] = (config >> 8) & 0x00FF;
	conf_buf[0] = config_reg;
	rc = i2c_write(&dev,conf_buf,3);
	if(rc < 0)
		return rc;
	return 0;
}
/**
 * @brief Resets the PLL Si5345 device by setting the reset bit in its reset register.
 * 
 * @return int Returns 0 on success, or a negative error code on failure.
 */
int reset_PLL_Si5345(struct DPB_I2cSensors *data){
	int rc = 0;
	struct I2cDevice dev = data->dev_pll_si5345;
	uint8_t page_buf[2] = {SI5345_PAGE_REG,0x00};
	uint8_t reset_buf[2] = {SI5345_RESET_REG,0x01};
	// Write page in page register
	rc = i2c_write(&dev,page_buf,2);
	if(rc < 0)
		return rc;

	// Write reset command
	rc = i2c_write(&dev,reset_buf,2);
	if(rc < 0)
		return rc;

	return 0;
}
/** @} */
/************************** JSON functions ******************************/
/** @defgroup json JSON related functions
 *  Slow control data is sent using JSON formatted strings. These functions are used to build
 *  JSON strings of different types (commands, monitoring, alarms...) and to interact with them to send through ZMQ to the DAQ
 *  @{
 */
/**
 * Parses monitoring float data into a JSON array so as to include it in a JSON object
 *
 * @param jsfps JSON array in which the data will be stored
 * @param sfp_num Number of measured channel (position in JSON array)
 * @param var_name Name of the measured magnitude
 * @param val Measured magnitude value in float format
 *
 * @return 0
 */
int parsing_mon_channel_data_into_object(json_object *jsfps,int sfp_num,const char *var_name, float val) {

	char buffer[512];
	struct json_object *jobj,*jdouble = NULL;
	jobj = json_object_array_get_idx(jsfps, sfp_num);
	if(jobj == NULL){
		jobj = json_object_new_object();
		sprintf(buffer, "%lf", (double) val);
		jdouble = json_object_new_double_s((double) val,buffer);
		json_object_object_add(jobj,var_name,jdouble);
		json_object_array_put_idx(jsfps,sfp_num,jobj);
	}
	else{
		sprintf(buffer, "%lf", (double) val);
		jdouble = json_object_new_double_s((double) val,buffer);
		json_object_object_add(jobj,var_name,jdouble);
	}
	return 0;
}
/**
 * Parses monitoring status data into a JSON array so as to include it in a JSON object
 *
 * @param jsfps JSON array in which the data will be stored
 * @param sfp_num Number of measured channel (position in JSON array)
 * @param var_name Name of the measured magnitude
 * @param val Measured magnitude value in int format. 1 means ON, 0 means OFF
 *
 * @return 0
 */
int parsing_mon_channel_status_into_object(json_object *jsfps,int sfp_num,const char *var_name, int val) {

	char buffer[16];
	struct json_object *jobj,*jstring = NULL;
	if(val){
		strcpy(buffer,"ON");
	}
	else{
		strcpy(buffer,"OFF");
	}
	jobj = json_object_array_get_idx(jsfps, sfp_num);
	if(jobj == NULL){
		jobj = json_object_new_object();
		jstring = json_object_new_string(buffer);
		json_object_object_add(jobj,var_name,jstring);
		json_object_array_add(jsfps,jobj);
	}
	else{
		jstring = json_object_new_string(buffer);
		json_object_object_add(jobj,var_name,jstring);
	}
	return 0;
}

/**
 * Parses monitoring status data into a JSON array so as to include it in a JSON object
 *
 * @param jsfps JSON array in which the data will be stored
 * @param sfp_num Number of measured channel (position in JSON array)
 * @param var_name Name of the measured magnitude
 * @param val Measured magnitude value in string format.
 *
 * @return 0
 */
int parsing_mon_channel_string_into_object(json_object *jsfps,int sfp_num,const char *var_name, char* val) {

	struct json_object *jobj,*jstring = NULL;
	jobj = json_object_array_get_idx(jsfps, sfp_num);
	if(jobj == NULL){
		jobj = json_object_new_object();
		if(val != NULL){
		jstring = json_object_new_string(val);
		}
		else{
			char temp[8];
			strcpy(temp,"ERROR");
			jstring = json_object_new_string(temp);
		}
		json_object_object_add(jobj,var_name,jstring);
		json_object_array_add(jsfps,jobj);
	}
	else{
		if(val != NULL){
		jstring = json_object_new_string(val);
		}
		else{
			char temp[8];
			strcpy(temp,"ERROR");
			jstring = json_object_new_string(temp);
		}
		json_object_object_add(jobj,var_name,jstring);
	}
	return 0;
}

/**
 * Parses monitoring channel integer data into a JSON array so as to include it in a JSON object
 * 
 * @param jsfps JSON array in which the data will be stored
 * @param sfp_num Number of measured channel (position in JSON array)
 * @param var_name Name of the measured magnitude
 * @param val Measured magnitude value in integer format.
 * 
 * @return 0
 */
int parsing_mon_channel_integer_into_object(json_object *jsfps,int sfp_num,const char *var_name, int val) {

	char buffer[512];
	struct json_object *jobj,*jint = NULL;
	jobj = json_object_array_get_idx(jsfps, sfp_num);
	if(jobj == NULL){
		jobj = json_object_new_object();
		sprintf(buffer, "%d", val);
		jint = json_object_new_int(val);
		json_object_object_add(jobj,var_name,jint);
		json_object_array_put_idx(jsfps,sfp_num,jobj);
	}
	else{
		sprintf(buffer, "%d", val);
		jint = json_object_new_int(val);
		json_object_object_add(jobj,var_name,jint);
	}
	return 0;
}
/**
 * Parses monitoring float data to include it directly in a JSON object
 *
 * @param jobj JSON object in which the data will be stored
 * @param var_name Name of the measured magnitude
 * @param val Measured magnitude value in float format
 *
 * @return 0
 */
int parsing_mon_environment_data_into_object(json_object *jobj,const char *var_name, float val) {

	char buffer[512];
	struct json_object *jdouble = NULL;
	sprintf(buffer, "%lf", (double) val);
	jdouble = json_object_new_double_s((double) val,buffer);
	json_object_object_add(jobj,var_name,jdouble);
	return 0;
}

/**
 * Parses monitoring integer data to include it directly in a JSON object
 *
 * @param jobj JSON object in which the data will be stored
 * @param var_name Name of the measured magnitude
 * @param val Measured magnitude value in integer format
 *
 * @return 0
 */
int parsing_mon_environment_integer_into_object(json_object *jobj,const char *var_name, int val) {

	char buffer[512];
	struct json_object *jint = NULL;
	sprintf(buffer, "%d", val);
	jint = json_object_new_int(val);
	json_object_object_add(jobj,var_name,jint);
	return 0;
}

/**
 * Parses monitoring status data to include it directly in a JSON object
 *
 * @param jobj JSON object in which the data will be stored
 * @param var_name Name of the measured magnitude
 * @param val Measured magnitude value in int format. 1 means ON, 0 means OFF
 *
 * @return 0
 */
int parsing_mon_environment_status_into_object(json_object *jobj,const char *var_name, int val) {

	char buffer[32];
	struct json_object *jstring = NULL;
	if(val){
		strcpy(buffer,"ON");
	}
	else{
		strcpy(buffer,"OFF");
	}
	jstring = json_object_new_string(buffer);
	json_object_object_add(jobj,var_name,jstring);
	return 0;
}

/**
 * Parses monitoring string data to include it directly in a JSON object
 *
 * @param jobj JSON object in which the data will be stored
 * @param var_name Name of the measured magnitude
 * @param val_str string to put in the value field of the JSON
 *
 * @return 0
 */
int parsing_mon_environment_string_into_object(json_object *jobj,const char *var_name, char* val_str) {

	struct json_object *jstring = NULL;
	if(val_str != NULL){
		jstring = json_object_new_string(val_str);
		}
	else{
		char temp[8];
		strcpy(temp,"ERROR");
		jstring = json_object_new_string(temp);
	}
	json_object_object_add(jobj,var_name,jstring);
	return 0;
}

/**
 * Parses alarms data into a JSON string and send it to socket
 *

 * @param chan Number of measured channel, if chan is 99 means channel will not be parsed
 * @param val Measured magnitude value
 * @param board Board that triggered the alarm
 * @param chip Name of the chip that triggered the alarm
 * @param ev_type Type of event that has occurred
 * @param timestamp Time when the event occurred
 * @param info_type Determines the reported event type (info: warning or critical)
 *
 *
 * @return 0 or negative integer if validation fails
 */
int alarm_json (const char *board,const char *chip,const char *ev_type, int chan, float val,uint64_t timestamp,const char *info_type)
{
	sem_wait(&alarm_sync);
	#ifdef DAQ_MODE
		char DAQ_alarm_msg[64];
		strcpy(DAQ_alarm_msg,info_type);
		strcat(DAQ_alarm_msg, ". ");
		strcat(DAQ_alarm_msg,"Board ");
		strcat(DAQ_alarm_msg,board);
		strcat(DAQ_alarm_msg,", Part ");
		strcat(DAQ_alarm_msg,chip);
		if (chan != 99){
			strcat(DAQ_alarm_msg," Channel ");
			char chan_str[8];
			sprintf(chan_str,"%d",chan);
			strcat(DAQ_alarm_msg, chan_str);
		}
		strcat(DAQ_alarm_msg," is ");
		char value_string[16];
		sprintf(value_string,"%3.4f",val);
		strcat(DAQ_alarm_msg,value_string);

		if(!strcmp(info_type,"warning")){
			DAQ_Inter->SendLog(DAQ_alarm_msg,ToolFramework::LogLevel::Warning);
		}
		else if(!strcmp(info_type,"critical")){
			DAQ_Inter->SendAlarm(DAQ_alarm_msg,true);
		}
		else{
			DAQ_Inter->SendLog(DAQ_alarm_msg,ToolFramework::LogLevel::Debug);
		}
	#else
		struct json_object *jalarm_data,*jboard,*jchip,*jtimestamp,*jchan,*jdouble,*jev_type, *j_level = NULL;
		jalarm_data = json_object_new_object();
		char buffer[512];

		if(timestamp == 0)
			timestamp = timestamp_ms();

		sprintf(buffer, "%lf", (double) val);

		jboard = json_object_new_string(board);

		json_object_object_add(jalarm_data,"board", jboard);

		j_level = json_object_new_string(info_type);
		jdouble = json_object_new_double_s((double) val,buffer);
		jchip = json_object_new_string(chip);
		jev_type = json_object_new_string(ev_type);
		jtimestamp = json_object_new_int64(timestamp);

		json_object_object_add(jalarm_data,"magnitudename", jchip);
		json_object_object_add(jalarm_data,"eventtype", jev_type);
		json_object_object_add(jalarm_data,"eventtimestamp", jtimestamp);
		json_object_object_add(jalarm_data,"level", j_level);

		if (chan != 99){
			jchan = json_object_new_int(chan);
			json_object_object_add(jalarm_data,"channel", jchan);
		}

		json_object_object_add(jalarm_data,"value", jdouble);


		const char *serialized_json = json_object_to_json_string(jalarm_data);
		int rc = json_schema_validate("JSONSchemaAlarms.json",serialized_json, "alarm_temp.json");
		if (rc) {
			DEBUG_PRINTF_1("Error validating JSON Schema\r\n");
			return rc;
		}
		else{
			if(!strcmp(info_type,"critical")){
				zmq_send(alarm_publisher, serialized_json, strlen(serialized_json), 0);
			}
			else{
				sem_wait(&sem_zmq_logging);
				zmq_send(logging_publisher, serialized_json, strlen(serialized_json), 0);
				sem_post(&sem_zmq_logging);
			}
		}
		json_object_put(jalarm_data);
	#endif
	sem_post(&alarm_sync);
	return 0;
}

/**
 * Parses alarms data into a JSON string and send it to socket
 *
 * @param chan Number of measured channel, if chan is 99 means channel will not be parsed (also indicates it is not SFP related)
 * @param chip Name of the chip that triggered the alarm
 * @param board Name of the board where the alarm is asserted
 * @param timestamp Time when the event occurred
 * @param info_type Determines the reported event type (info,warning or critical)
 * @param status "ON" or "OFF" to indicate which status should be sent
 *
 *
 * @return 0 or negative integer if validation fails
 */
int status_alarm_json (const char *board,const char *chip, int chan,uint64_t timestamp, const char *info_type, const char *status)
{
	sem_wait(&alarm_sync);
	#ifdef DAQ_MODE
		char DAQ_alarm_msg[256];
		strcpy(DAQ_alarm_msg,info_type);
		strcat(DAQ_alarm_msg, ". ");
		strcat(DAQ_alarm_msg,"Board ");
		strcat(DAQ_alarm_msg,board);
		strcat(DAQ_alarm_msg,", Part ");
		strcat(DAQ_alarm_msg,chip);
		if (chan != 99){
			strcat(DAQ_alarm_msg," Channel ");
			char chan_str[8];
			sprintf(chan_str,"%d",chan);
			strcat(DAQ_alarm_msg, chan_str);
		}
		strcat(DAQ_alarm_msg," is ");
		strcat(DAQ_alarm_msg,status);

		if(!strcmp(info_type,"warning")){
			DAQ_Inter->SendLog(DAQ_alarm_msg,ToolFramework::LogLevel::Warning);
		}
		else if(!strcmp(info_type,"critical")){
			DAQ_Inter->SendAlarm(DAQ_alarm_msg,true);
		}
		else{
			DAQ_Inter->SendLog(DAQ_alarm_msg,ToolFramework::LogLevel::Debug);
		}

		strcpy(DAQ_alarm_msg,"");
	#else
		struct json_object *jalarm_data,*jboard,*jchip,*jtimestamp,*jchan,*jstatus,*j_level = NULL;
		jalarm_data = json_object_new_object();

		uint64_t timestamp_msg = timestamp_ms();

		jboard = json_object_new_string(board);

		json_object_object_add(jalarm_data,"board", jboard);

		jchip = json_object_new_string(chip);
		jtimestamp = json_object_new_int64(timestamp_msg);
		j_level = json_object_new_string(info_type);

		json_object_object_add(jalarm_data,"magnitudename", jchip);
		json_object_object_add(jalarm_data,"eventtimestamp", jtimestamp);
		json_object_object_add(jalarm_data,"level", j_level);

		if (chan != 99){
			jchan = json_object_new_int(chan);
			json_object_object_add(jalarm_data,"channel", jchan);
		}
		jstatus = json_object_new_string(status);

		json_object_object_add(jalarm_data,"value", jstatus);

		const char *serialized_json = json_object_to_json_string(jalarm_data);
		int rc = json_schema_validate("JSONSchemaAlarms.json",serialized_json, "alarm_temp.json");
		if (0) {
			DEBUG_PRINTF_1("Error validating JSON Schema\r\n");
			return -1;
		}
		else{
			if(!strcmp(info_type,"critical")){
				zmq_send(alarm_publisher, serialized_json, strlen(serialized_json), 0);
			}
			else{
				sem_wait(&sem_zmq_logging);
				zmq_send(logging_publisher, serialized_json, strlen(serialized_json), 0);
				sem_post(&sem_zmq_logging);
			}		
		}
		json_object_put(jalarm_data);
	#endif
	sem_post(&alarm_sync);
	return 0;
}
/**
 * Parses command response into a JSON string and send it to socket
 *
 * @param msg_id Message ID
 * @param val read value
 * @param cmd_reply Stores CMD JSON reply to send it
 *
 * @return 0 or negative integer if validation fails
 */
int command_response_json (int msg_id, float val, char* cmd_reply)
{
	json_object *jcmd_data = json_object_new_object();

	char buffer[512];
	char msg_date[64];
	char uuid[64];
	time_t t = timestamp_ms();
	struct tm  tms = * localtime(&t);
	struct timespec now;

	int year = tms.tm_year+1900;
	int mon  = tms.tm_mon+1;
	int day  = tms.tm_mday;
	int hour = tms.tm_hour;
	int min  = tms.tm_min;
	int sec = tms.tm_sec;

	clock_gettime( CLOCK_REALTIME, &now );
	int msec=now.tv_nsec / 1000000;

	snprintf(msg_date, sizeof(msg_date), "%d-%d-%dT%d:%d:%d.%dZ",year,mon,day,hour,min,sec,msec);

	sprintf(buffer, "%lf", (double) val);
	gen_uuid(uuid);
	json_object *jmsg_id = json_object_new_int(msg_id);
	json_object *jmsg_time = json_object_new_string(msg_date);
	json_object *jmsg_type = json_object_new_string("Command reply");
	json_object *juuid = json_object_new_string(uuid);
	json_object *jval = json_object_new_double_s((double) val,buffer);


	json_object_object_add(jcmd_data,"msg_id",jmsg_id);
	json_object_object_add(jcmd_data,"msg_time",jmsg_time);
	json_object_object_add(jcmd_data,"msg_type",jmsg_type);
	json_object_object_add(jcmd_data,"msg_value", jval);
	json_object_object_add(jcmd_data,"uuid", juuid);

	const char *serialized_json = json_object_to_json_string(jcmd_data);
	int rc = json_schema_validate("JSONSchemaSlowControl.json",serialized_json, "cmd_temp.json");
	if (rc) {
		DEBUG_PRINTF_1("Error in command response validation\r\n");
		return rc;
	}
	strcpy(cmd_reply,serialized_json);
	//zmq_send(cmd_router, serialized_json, strlen(serialized_json), 0);
	json_object_put(jcmd_data);
	return 0;
}

/**
 * Parses command response into a JSON string and send it to socket
 *
 * @param msg_id Message ID
 * @param val read value (1 is ON and 0 is OFF), if operation is set val = 99, JSON value field = OK , else is error, JSON value = ERROR
 * @param cmd_reply Stores CMD JSON reply to send it
 *
 * @return 0 or negative integer if validation fails
 */
int command_status_response_json (int msg_id,int val,char* cmd_reply)
{
	json_object *jcmd_data = json_object_new_object();
	char msg_date[64];
	char uuid[64];
	time_t t = timestamp_ms();
	struct tm  tms = * localtime(&t);
	struct timespec now;

	int year = tms.tm_year+1900;
	int mon  = tms.tm_mon+1;
	int day  = tms.tm_mday;
	int hour = tms.tm_hour;
	int min  = tms.tm_min;
	int sec = tms.tm_sec;

	clock_gettime( CLOCK_REALTIME, &now );
	int msec=now.tv_nsec / 1000000;

	snprintf(msg_date, sizeof(msg_date), "%d-%d-%dT%d:%d:%d.%dZ",year,mon,day,hour,min,sec,msec);
	gen_uuid(uuid);
	json_object *jval;
	json_object *jmsg_id = json_object_new_int(msg_id);
	json_object *jmsg_time = json_object_new_string(msg_date);
	json_object *jmsg_type = json_object_new_string("Command reply");
	json_object *juuid = json_object_new_string(uuid);

	if(val == 99)
		jval = json_object_new_string("OK");
	else if(val == 1)
		jval = json_object_new_string("ON");
	else if(val == 0)
		jval = json_object_new_string("OFF");
	else if (val == -ERRSET)
		jval = json_object_new_string("ERROR: SET operation not successful");
	else if (val == -ERRREAD)
		jval = json_object_new_string("ERROR: READ operation not successful");
	else
		jval = json_object_new_string("ERROR: Command not valid");

	json_object_object_add(jcmd_data,"msg_id",jmsg_id);
	json_object_object_add(jcmd_data,"msg_time",jmsg_time);
	json_object_object_add(jcmd_data,"msg_type",jmsg_type);
	json_object_object_add(jcmd_data,"msg_value", jval);
	json_object_object_add(jcmd_data,"uuid", juuid);
//	const char *serialized_json1 = json_object_to_json_string(jmsg_id);
//	const char *serialized_json2 = json_object_to_json_string(jmsg_time);
//	const char *serialized_json3 = json_object_to_json_string(jmsg_type);
//	const char *serialized_json4 = json_object_to_json_string(jval);
//	const char *serialized_json5 = json_object_to_json_string(juuid);
	const char *serialized_json = json_object_to_json_string(jcmd_data);
	int rc = json_schema_validate("JSONSchemaSlowControl.json",serialized_json, "cmd_temp.json");
	if (rc) {
		DEBUG_PRINTF_1("Error in command response status validation\r\n");
		return rc;
	}
	strcpy(cmd_reply,serialized_json);
	//zmq_send(cmd_router, serialized_json, strlen(serialized_json), 0);
	json_object_put(jcmd_data);
	return 0;
}

/**
 * Parses command response into a JSON string and send it to socket
 *
 * @param msg_id Message ID
 * @param val read value in string
 * @param cmd_reply Stores CMD JSON reply to send it
 *
 * @return 0 or negative integer if validation fails
 */
int command_response_string_json(int msg_id, char *val, char* cmd_reply)
{
	json_object *jcmd_data2 = json_object_new_object();
	char msg_date[64];
	char uuid[64];
	time_t t = timestamp_ms();
	struct tm  tms = * localtime(&t);
	struct timespec now;

	int year = tms.tm_year+1900;
	int mon  = tms.tm_mon+1;
	int day  = tms.tm_mday;
	int hour = tms.tm_hour;
	int min  = tms.tm_min;
	int sec = tms.tm_sec;

	clock_gettime( CLOCK_REALTIME, &now );
	int msec=now.tv_nsec / 1000000;

	snprintf(msg_date, sizeof(msg_date), "%d-%d-%dT%d:%d:%d.%dZ",year,mon,day,hour,min,sec,msec);

	gen_uuid(uuid);
	json_object *jmsg_id2 = json_object_new_int(msg_id);
	json_object *jmsg_time2 = json_object_new_string(msg_date);
	json_object *jmsg_type2 = json_object_new_string("Command reply");
	json_object *juuid2 = json_object_new_string(uuid);
	json_object *jval2 = json_object_new_string(val);

	json_object_object_add(jcmd_data2,"msg_id",jmsg_id2);
	json_object_object_add(jcmd_data2,"msg_time",jmsg_time2);
	json_object_object_add(jcmd_data2,"msg_type",jmsg_type2);
	json_object_object_add(jcmd_data2,"msg_value", jval2);
	json_object_object_add(jcmd_data2,"uuid", juuid2);
	const char *serialized_json = json_object_to_json_string(jcmd_data2);
	int rc = json_schema_validate("JSONSchemaSlowControl.json",serialized_json, "cmd_temp.json");
	if (rc) {
		json_object_object_del(jcmd_data2,"msg_value");
		char not_valid[128];
		sprintf(not_valid, "ERROR: Response not valid, it was %s", val);
		jval2 = json_object_new_string(not_valid);
		json_object_object_add(jcmd_data2,"msg_value", jval2);
		serialized_json = json_object_to_json_string(jcmd_data2);
		strcpy(cmd_reply,serialized_json);
		json_object_put(jcmd_data2);
		DEBUG_PRINTF_1("Error in command response status validation\r\n");
		return rc;
	}
	strcpy(cmd_reply,serialized_json);
	//zmq_send(cmd_router, serialized_json, strlen(serialized_json), 0);
	json_object_put(jcmd_data2);
	return 0;
}
/**
 * Validates generated JSON string with a validation schema
 *
 * @param schema Name of validation schema file
 * @param json_string JSON string to be validated
 * @param temp_file Name of Temporal File
 *
 * @return 0 if correct, negative integer if validation failed
 */
int json_schema_validate (const char *schema,const char *json_string, const char *temp_file)
{
	sem_wait(&sem_valid);
	FILE* fptr;
	regex_t r1;
	int data =regcomp(&r1, "document is valid.*", 0);
	char file_path[64];
	char schema_path[64];
	strcpy(file_path,"/home/petalinux/");
	strcpy(schema_path,"/home/petalinux/dpb2_json_schemas/");

	strcat(file_path,temp_file);
	strcat(schema_path,schema);
	fptr =  fopen(file_path, "a");
	if(fptr == NULL){
		regfree(&r1);
		return -EINVAL;
	}
	fwrite(json_string,sizeof(char),strlen(json_string),fptr);
	fclose(fptr);

	char command[128];
	char path[64];
	strcpy(command,"/usr/bin/json-schema-validate ");
	strcat(command,schema_path);
	strcat(command," < ");
	strcat(command,file_path);

	int  stderr_bk; //is fd for stderr backup
	stderr_bk = dup(fileno(stderr));

	int pipefd[2];
	pipe2(pipefd, 0); // (O_NONBLOCK);

	// What used to be stderr will now go to the pipe.
	dup2(pipefd[1], fileno(stderr));
	fflush(stderr);//flushall();
	/* Open the command for reading. */
	if (system(command) == -1) {
		remove(file_path);
		regfree(&r1);
		dup2(stderr_bk, fileno(stderr));//restore
		close(stderr_bk);
		close(pipefd[0]);
		close(pipefd[1]);
		sem_post(&sem_valid);
		DEBUG_PRINTF_2("Failed to run command\n" );
		return -1;
	}
	close(pipefd[1]);
	dup2(stderr_bk, fileno(stderr));//restore
	close(stderr_bk);

	read(pipefd[0], path, 64);
	remove(file_path);
	close(pipefd[0]);

	data = regexec(&r1, path, 0, NULL, 0);
	if(data){
		DEBUG_PRINTF_2("Error: JSON schema not valid\n" );
		regfree(&r1);
		sem_post(&sem_valid);
		return -EINVAL;
	}
	regfree(&r1);
	sem_post(&sem_valid);
	return 0;
}
/** @} */
/************************** GPIO functions ******************************/
/** @defgroup gpio GPIO related functions
 *  Some slow control data is taken by reading GPIOs through sysfs or setting vallues using other output GPIOs.
 *  These functions implement the required functionalities to use GPIO for these tasks, from creating the required sysfs directories and interacting with them.
 *  @{
 */
/**
 * Gets GPIO base address
 *
 * @param address pointer where the read GPIO base address plus corresponding offset will be stored
 *
 * @return 0
 */
int get_GPIO_base_address(int *address){

	char GPIO_dir[64] = "/sys/class/gpio/";
	regex_t r1,r2;
	DIR *dp;
	FILE *GPIO;

	int data = 0;
	int data2 = 0;
	int i = 0;
	char *arr[8];
	char label_str[64];
	struct dirent *entry;
	dp = opendir (GPIO_dir);

	data = regcomp(&r1, "gpiochip.*", 0);
	data2 = regcomp(&r2, "zynqmp_gpio.*", 0);


	while ((entry = readdir (dp)) != NULL){
		data = regexec(&r1, entry->d_name, 0, NULL, 0);
		if(data == 0){
			arr[i] = entry->d_name;
			i++;
		}
	}
	for(int j=0; j<i; j++){

		strcat(GPIO_dir,arr[j]);
		strcat(GPIO_dir,"/label");
		GPIO = fopen(GPIO_dir,"r");

		strcpy(GPIO_dir,"/sys/class/gpio/");
		fread(label_str, sizeof("zynqmp_gpio\n"), 1, GPIO);
		data2 = regexec(&r2, label_str, 0, NULL, 0);
		//fwrite(label_str, bytes, 1, stdout);
		if(data2 == 0){
		    	fclose(GPIO);
		    	strcat(GPIO_dir,arr[j]);
		    	strcat(GPIO_dir,"/base");
		    	GPIO = fopen(GPIO_dir,"r");
		    	fseek(GPIO, 0, SEEK_END);
		    	long fsize = ftell(GPIO);
		    	fseek(GPIO, 0, SEEK_SET);  /* same as rewind(f); */

		    	char *add_string = static_cast<char *>(malloc(fsize + 1));
		    	fread(add_string, fsize, 1, GPIO);
		    	address[0] = (int) atof(add_string) + 78 ;
		    	free(add_string);
				fclose(GPIO);
				break;
			}
		fclose(GPIO);
	}
	closedir(dp);
	regfree(&r1);
	regfree(&r2);
	return 0;
}

/**
 * Writes into a given GPIO address
 *
 * @param address GPIO address offset (from base address calculated from get_base_address) where the value is going to be written
 * @param value value which will be written (0 o 1)
 *
 * @return 0 if worked correctly, if not returns a negative integer.
 */
int write_GPIO(int address, int value){

	sem_wait(&file_sync);
	char cmd1[64];
	char cmd2[64];
	char dir_add[64];
	char val_add[64];
    FILE *fd1;
    FILE *fd2;
    char val[1];
    char dir[8] = "out";

    if((value != 0) && (value != 1) ){
		sem_post(&file_sync);
    	return -EINVAL;
	}

    val[0] = value + '0';
	int add = address + GPIO_BASE_ADDRESS;

    snprintf(dir_add, 64, "/sys/class/gpio/gpio%d/direction", add);
    snprintf(val_add, 64, "/sys/class/gpio/gpio%d/value", add);

    fd1 = fopen(dir_add,"w");
	if(fd1 == NULL){
		sem_post(&file_sync);
		return -EINVAL;
	}

	/* Check that out is not already written, as rewriting it can cause unexpected changes of value*/
	fseek(fd1, 0, SEEK_END);
	long fsize = ftell(fd1);
	fseek(fd1, 0, SEEK_SET);  /* same as rewind(f); */
	char *dir_string = static_cast<char *>(malloc(fsize + 1));
	fread(dir_string, fsize, 1, fd1);
	if(strcmp(dir_string,"out")){
		fwrite(dir, sizeof(dir), 1,fd1);
	}
    fclose(fd1);
	free(dir_string);

    fd2 = fopen(val_add,"w");
    fwrite(val,sizeof(val), 1,fd2);
    fclose(fd2);

	sem_post(&file_sync);
	return 0;
}

/**
 * Reads from a GPIO address and stores the result in value
 *
 * @param address GPIO address offset (from base address calculated from get_base_address) where the desired value is stored
 * @param value pointer where the read value will be stored
 *
 * @return 0 if worked correctly, if not returns a negative integer.
 */
int read_GPIO(int address,int *value){

	sem_wait(&file_sync);
	char cmd1[64];
	char cmd2[64];
	char dir_add[64];
	char val_add[64];
    FILE *fd1;
    char dir[8] = "in";
    FILE *GPIO_val;

	int add = address + GPIO_BASE_ADDRESS;
    snprintf(dir_add, 64, "/sys/class/gpio/gpio%d/direction", add);
    snprintf(val_add, 64, "/sys/class/gpio/gpio%d/value", add);


    fd1 = fopen(dir_add,"w");
	if(fd1 == NULL){
        sem_post(&file_sync);
        return -EINVAL;
    }
    fwrite(dir, sizeof(dir), 1,fd1);
    fclose(fd1);

    GPIO_val = fopen(val_add,"r");
	if(GPIO_val == NULL){
        sem_post(&file_sync);
        return -EINVAL;
    }
	fseek(GPIO_val, 0, SEEK_END);
	long fsize = ftell(GPIO_val);
	fseek(GPIO_val, 0, SEEK_SET);  /* same as rewind(f); */

	char *value_string = static_cast<char *>(malloc(fsize + 1));
	fread(value_string, fsize, 1, GPIO_val);
	value[0] = (int) atof(value_string);
	fclose(GPIO_val);
	free(value_string);

	sem_post(&file_sync);
	return 0;
}

/**
 * Polls from a GPIO address to see if the value changed
 *
 * @param GPIO_val File descriptor. This function needs to pass the file descriptor already opened from the outside and will not be closed when this function returns. This is done to ensure that polling catches the events generated during the whole execution flow
 * @param address GPIO address offset (from base address calculated from get_base_address) where the desired value is stored
 * @param val__num if there is a new event, the value of the GPIO is saved into the variable that is pointed by val_num
 *
 * @return 0 if worked correctly, if not returns a negative integer.
 */
int poll_GPIO(int GPIO_val, int address, int *val_num){

	sem_wait(&file_sync);
	char cmd1[64];
	char cmd2[64];
	char dir_add[64];
	char val_add[64];
    FILE *fd1;
    char dir[8] = "in";
    int poll_ret,rc;
	struct pollfd poll_gpio;
	char value[4];
	uint64_t timestamp;

	int add = address + GPIO_BASE_ADDRESS;

    snprintf(dir_add, 64, "/sys/class/gpio/gpio%d/direction", add);
    snprintf(val_add, 64, "/sys/class/gpio/gpio%d/value", add);


    fd1 = fopen(dir_add,"w");
	if(fd1 == NULL){
        sem_post(&file_sync);
        return -EINVAL;
    }
    fwrite(dir, sizeof(dir), 1,fd1);
    fclose(fd1);

	// file descriptor from SW is being polled
    poll_gpio.fd = GPIO_val; 
    // poll events in GPIO 
    poll_gpio.events = POLL_GPIO;
    poll_gpio.revents = 0;

	poll_ret = poll(&poll_gpio, 1, 0);

	if(!poll_ret) {
		rc = 0;
	}
	else if((poll_gpio.revents) & (POLL_GPIO)){
		rc = -ALARMTRG;
		lseek(GPIO_val, 0, SEEK_SET);
        read(GPIO_val, value, 1); // read GPIO value
		value[1] = '\0';
		val_num[0] = atoi(value);
	}
	else{
		rc = -1;
	}

	sem_post(&file_sync);
	return rc;
}

/**
 * Writes edge for interrupt triggering into a given GPIO address
 *
 * @param address GPIO address offset (from base address calculated from get_base_address) where the value is going to be written
 * @param edge value which will be written (falling, rising,both or none)
 *
 * @return 0 if worked correctly, if not returns a negative integer.
 */
int write_GPIO_edge(int address, char* edge){

	sem_wait(&file_sync);
	char cmd1[64];
	char cmd2[64];
	char dir_add[64];
    FILE *fd1;
    char dir[8] = "out";

    if(strcmp(edge,"falling") && strcmp(edge,"rising") && strcmp(edge,"both") && strcmp(edge,"none")){
		sem_post(&file_sync);
    	return -EINVAL;
	}
	int add = address + GPIO_BASE_ADDRESS;

    snprintf(dir_add, 64, "/sys/class/gpio/gpio%d/edge", add);

    fd1 = fopen(dir_add,"w");
    fwrite(edge, sizeof(edge), 1,fd1);
    fclose(fd1);

	sem_post(&file_sync);
	return 0;
}

/**
 * Unexport possible remaining GPIO files when terminating app
 *
 */
void unexport_GPIO(){

	char GPIO_dir[64] = "/sys/class/gpio/";
	regex_t r1;
	DIR *dp;

	int data = 0;
	int i = 0;
	char *arr[128];
	char *num_str;
	char cmd[64];
	int GPIO_num;
	struct dirent *entry;
	dp = opendir (GPIO_dir);

	data = regcomp(&r1, "gpio4.*", 0);

	while ((entry = readdir (dp)) != NULL){
		data = regexec(&r1, entry->d_name, 0, NULL, 0);
		if(data == 0){
			arr[i] = entry->d_name;
			i++;
		}
	}
	for(int j=0; j<i; j++){
		num_str = strtok(arr[j],"gpio");
		GPIO_num = atoi(num_str);
		for(int l=0; l<TOTAL_GPIO_NUMBER; l++){
			if(GPIO_num == (l+ GPIO_BASE_ADDRESS)){
				snprintf(cmd, sizeof(cmd), "echo %d > /sys/class/gpio/unexport", GPIO_num);
				system(cmd);
				break;
			}
		}
	}
	closedir(dp);
	regfree(&r1);
	return;
}


/**
 * Checks from GPIO if Ethernet Links status and reports it
 *
 * @param eth_interface Name of the Ethernet interface
 * @param status value of the Ethernet interface status
 *
 * @return  0 if parameters are OK, if not negative integer
 */
int eth_link_status (const char *eth_interface, int *status)
{
	char line[128];
	char cmd[64];
	int rc = -EINVAL;

	snprintf(cmd, sizeof(cmd), "ethtool %s | grep 'Link detected'", eth_interface);

	sem_wait(&file_sync);
	FILE *link_file = popen(cmd, "r");
	if(link_file == NULL){
		DEBUG_PRINTF_2("Error: Failed to run ethtool for %s\r\n",eth_interface);
		sem_post(&file_sync);
		return -EINVAL;
	}
	// Expected output: "\tLink detected: yes" or "\tLink detected: no"
	if(fgets(line, sizeof(line), link_file) != NULL){
		char *value = strstr(line, "Link detected:");
		if(value != NULL){
			value += strlen("Link detected:");
			while(*value == ' ' || *value == '\t')
				value++;
			if(strncmp(value, "yes", 3) == 0){
				status[0] = 1;
				rc = 0;
			}
			else if(strncmp(value, "no", 2) == 0){
				status[0] = 0;
				rc = 0;
			}
		}
	}
	pclose(link_file);
	sem_post(&file_sync);
	if(rc){
		DEBUG_PRINTF_2("Error: Could not read link status of %s\r\n",eth_interface);
	}
	return rc;
}

/**
 * Updates Ethernet interface status to ON/OFF
 *
 * @param eth_interface Name of the Ethernet interface
 * @param val value of the Ethernet interface status
 *
 * @return  0 if parameters are OK, if not negative integer
 */
int eth_link_status_config (const char *eth_interface, int val)
{
	const char *eth_link;
	char cmd[64];
	int index;
	if(eth_interface == NULL){
		return -EINVAL;
	}
	if(strcmp(eth_interface,"ETH0") == 0){
		eth_link = "eth0";
		index = 0;
	}
	else if(strcmp(eth_interface,"ETH1") == 0){
		eth_link = "eth1";
		index = 1;
	}
	else{
		LOG_PRINTF("Error: Invalid Ethernet interface %s. Use ETH0 or ETH1\r\n",eth_interface);
		return -EINVAL;
	}
	if(val != 0 && val != 1){
		return -EINVAL;
	}
	snprintf(cmd, sizeof(cmd), "ifconfig %s %s", eth_link, (val == 1) ? "up" : "down");
	int rc = system(cmd);
	if(rc == -1 || !WIFEXITED(rc) || WEXITSTATUS(rc) != 0){
		LOG_PRINTF("Error: Command '%s' failed\r\n",cmd);
		return -EINVAL;
	}
	// Only update the shutdown flag once the interface has really changed
	eths_shutdown[index] = (val == 1) ? 0 : 1;
	return 0;
}

/** @brief sysfs file that holds the active slave of the DAQ bonding interface */
#define BOND_ACTIVE_SLAVE_FILE "/sys/devices/virtual/net/daq-bond/bonding/active_slave"

/**
 * Selects the active slave in the DAQ bonding interface
 *
 * The slave is only switched if its Ethernet link is detected.
 *
 * @param link Link to use as active slave: "MAIN" (eth0) or "BACKUP" (eth1)
 *
 * @return  0 if parameters are OK, if not negative integer
 */
int eth_slave_select_config (const char *link)
{
	const char *eth_link;
	if(link == NULL){
		return -EINVAL;
	}
	if(strcmp(link,"MAIN") == 0){
		eth_link = "eth0";
	}
	else if(strcmp(link,"BACKUP") == 0){
		eth_link = "eth1";
	}
	else{
		LOG_PRINTF("Error: Invalid bonding slave %s. Use MAIN or BACKUP\r\n",link);
		return -EINVAL;
	}
	// Check if the link is detected before selecting it as active slave
	int eth_status = 0;
	int rc = eth_link_status(eth_link,&eth_status);
	if (rc) {
		DEBUG_PRINTF_2("Error reading %s link status\r\n",eth_link);
		return rc;
	}
	if(eth_status == 0){
		LOG_PRINTF("Error: Not switching to %s because link is down\r\n",eth_link);
		return -EINVAL;
	}
	// Switch active slave in bonding interface
	FILE *active_slave_file = fopen(BOND_ACTIVE_SLAVE_FILE, "w");
	if (active_slave_file == NULL) {
		DEBUG_PRINTF_2("Error: Failed to open active_slave file\r\n");
		return -EINVAL;
	}
	// sysfs reports a rejected value when the buffer is flushed, so check both calls
	int wr = fprintf(active_slave_file, "%s", eth_link);
	if (fclose(active_slave_file) != 0 || wr < 0) {
		LOG_PRINTF("Error: Bonding rejected %s as active slave\r\n",eth_link);
		return -EINVAL;
	}
	LOG_PRINTF("Bonding active slave switched to %s (%s)\r\n",link,eth_link);
	return 0;
}

/**
 * Checks the current active slave in the DAQ bonding interface
 *
 * @param active_slave Stores "MAIN" (eth0) or "BACKUP" (eth1). Must hold at least 8 characters
 *
 * @return 0 if successful, -EINVAL if an error occurred or there is no known active slave
 */
int eth_slave_status(char *active_slave)
{
	char eth_link[32];
	FILE *active_slave_file = fopen(BOND_ACTIVE_SLAVE_FILE, "r");
	if (active_slave_file == NULL) {
		DEBUG_PRINTF_2("Error: Failed to open active_slave file\r\n");
		return -EINVAL;
	}
	// The file is empty when there is no active slave
	int n = fscanf(active_slave_file, "%31s", eth_link);
	fclose(active_slave_file);
	if (n != 1) {
		DEBUG_PRINTF_2("Error: No active slave in the bonding interface\r\n");
		return -EINVAL;
	}
	if (strcmp(eth_link,"eth0") == 0) {
		strcpy(active_slave,"MAIN");
	}
	else if (strcmp(eth_link,"eth1") == 0) {
		strcpy(active_slave,"BACKUP");
	}
	else {
		DEBUG_PRINTF_2("Error: Unknown active slave %s\r\n",eth_link);
		return -EINVAL;
	}
	return 0;
}

/**
* Checks from GPIO if Ethernet Links status has changed from up to down and reports it if necessary
*
* @param str Name of the Ethernet interface
* @param flag value of the Ethernet interface flag, determines if the link was previously up
*
* @return  0 if parameters OK and reports the event, if not returns negative integer.
*/
int eth_down_alarm(const char *str,int *flag){

	int eth_status[1];
	int rc = 0;
	uint64_t timestamp ;

    if((flag[0] != 0) && (flag[0] != 1)){
    	return -EINVAL;
    }
	if((strcmp(str,"eth0")) && (strcmp(str,"eth1"))){
		return -EINVAL;}

	rc = eth_link_status(str,&eth_status[0]);
	if (rc) {
		DEBUG_PRINTF_2("Error\r\n");
		return rc;
	}
	if((flag[0] == 0) & (eth_status[0] == 1)){
		flag[0] = eth_status[0];
	if(!(strcmp(str,"eth0"))){
			timestamp = timestamp_ms();
			rc = status_alarm_json("DPB","Main Ethernet Link Status",99,timestamp,"info","ON");
			return rc;
		}
		else if(!(strcmp(str,"eth1"))){
			timestamp = timestamp_ms();
			rc = status_alarm_json("DPB","Backup Ethernet Link Status",99,timestamp,"info","ON");
			return rc;
		}	
	}
	if((flag[0] == 1) & (eth_status[0] == 0)){
		flag[0] = eth_status[0];
		if(!(strcmp(str,"eth0"))){
			timestamp = timestamp_ms();
			rc = status_alarm_json("DPB","Main Ethernet Link Status",99,timestamp,"critical","OFF");
			return rc;
		}
		else if(!(strcmp(str,"eth1"))){
			timestamp = timestamp_ms();
			rc = status_alarm_json("DPB","Backup Ethernet Link Status",99,timestamp,"critical","OFF");
			return rc;
		}
	}
	return 0;
}
/**
* Checks from GPIO if Aurora Links status has changed from up to down and reports it if necessary
 *
 * @param aurora_link Choose main or backup link of Dig0 or Dig1 (O: Dig0 Main, 1: Dig0 Backup, 2: Dig1 Main, 3: Dig1 Backup)
 * @param flag indicates current status of the link
 *
 * @return  0 if parameters are OK, if not negative integer
 */
int aurora_down_alarm(int aurora_link, int *flag){

	int aurora_status[1];
	int rc = 0;
	int rc_poll = 0;
	int address = 0;
	uint64_t timestamp ;
	char link_id[64] = "Aurora Main Link Status";

    if((flag[0] != 0) && (flag[0] != 1)){
    	return -EINVAL;
    }
	if((aurora_link>3) | (aurora_link<0)){
		return -EINVAL;}
	switch(aurora_link){
	case 0:
		address = DIG0_MAIN_AURORA_LINK;
		strcpy(link_id, "Aurora Main Link Status");
		rc_poll = poll_GPIO(dig0_aurora_main_fd,DIG0_MAIN_AURORA_LINK,&dig0_aurora_main_val);
		aurora_status[0] = dig0_aurora_main_val;
		break;
	case 1:
		address = DIG0_BACKUP_AURORA_LINK;
		strcpy(link_id, "Aurora Backup Link Status");
		rc_poll = poll_GPIO(dig0_aurora_backup_fd,DIG0_BACKUP_AURORA_LINK,&dig0_aurora_backup_val);
		aurora_status[0] = dig0_aurora_backup_val;
		break;
	case 2:
		address = DIG1_MAIN_AURORA_LINK;
		strcpy(link_id, "Aurora Main Link Status");
		rc_poll = poll_GPIO(dig1_aurora_main_fd,DIG1_MAIN_AURORA_LINK,&dig1_aurora_main_val);
		aurora_status[0] = dig1_aurora_main_val;
		break;
	case 3:
		address = DIG1_BACKUP_AURORA_LINK;
		strcpy(link_id, "Aurora Backup Link Status");
		rc_poll = poll_GPIO(dig1_aurora_backup_fd,DIG1_BACKUP_AURORA_LINK,&dig1_aurora_backup_val);
		aurora_status[0] = dig1_aurora_backup_val;
		break;
	default:
		return -EINVAL;
	}

	if(rc_poll == -ALARMTRG){
		if(aurora_status[0] == 1){
			if(aurora_link<2){
				timestamp = timestamp_ms();
				rc = status_alarm_json("DIG0",link_id,99,timestamp,"info", "ON");
				return rc;
			}
			else{
				timestamp = timestamp_ms();
				rc = status_alarm_json("DIG1",link_id,99,timestamp,"info", "ON");
				return rc;
			}
		}
		else if(aurora_status[0] == 0){
			if(aurora_link<2){
				timestamp = timestamp_ms();
				rc = status_alarm_json("DIG0",link_id,99,timestamp,"critical", "OFF");
				return rc;
			}
			else{
				timestamp = timestamp_ms();
				rc = status_alarm_json("DIG1",link_id,99,timestamp,"critical", "OFF");
				return rc;
			}
		}
	}
	return 0;
}
/**
* Checks from GPIO if PLL is locked (Si5345 on carrier). The lock monitoring variable is changed if some event has happened
 *
 * @param void
 *
 * @return  always 0
 */
int pll_not_locked_alarm(){
	int rc;
	uint64_t timestamp ;
	rc = poll_GPIO(pll_locked_fd,PLL_LOL_N,&pll_locked_val);
	if(rc == -ALARMTRG){
		timestamp = timestamp_ms();
		if(pll_locked_val){
			rc = status_alarm_json("DPB","PLL Lock",99,timestamp,"info", "ON");
		}
		else {
			rc = status_alarm_json("DPB","PLL Lock",99,timestamp,"critical", "OFF");
		}
	}
	return 0;
}

/**
* Checks from GPIO if TDM is locked (Link to the TDM board). The lock monitoring variable is changed if some event has happened
 *
 * @param void
 *
 * @return  always 0
 */
int tdm_not_locked_alarm(struct DPB_I2cSensors *data){
	int rc;
	uint64_t timestamp ;
	rc = poll_GPIO(tdm_locked_fd,TDM_DPB_LOCK,&tdm_locked_val);
	if(rc == -ALARMTRG){
		timestamp = timestamp_ms();
		if(tdm_locked_val){
			rc = status_alarm_json("DPB","TDM Lock",99,timestamp,"info", "ON");
		}
		else {
			rc = status_alarm_json("DPB","TDM Lock",99,timestamp,"critical", "OFF");
			DEBUG_PRINTF_1("TDM Lock lost, resetting PLL\r\n");
			reset_PLL_Si5345(data);
		}
	}
	return 0;
}
/** @} */
/************************** ZMQ Functions******************************/
/** @defgroup zmq ZMQ related functions
 *  Slow control data is sent through ZeroMQ sockets. These functions provide the ZeroMQ related functions to create and destroy the used ZMQ sockets.
 *  These functions are expected to be replaced by DAQ libraries once released
 *  @{
 */
/**
 * Initializes ZMQ monitoring, command and alarms sockets
 *
 *
 * @return 0 if parameters OK and reports the event. If not returns negative integer.
 */
int zmq_socket_init (){

	int rc = 0;
	int linger = 0;
	int sndhwm_mon_cmd_config = 1;
	int sndhwm_alarms = 6;
	int sndhwm_logging = 20;
	size_t sndhwm_mon_cmd_size = sizeof(sndhwm_mon_cmd_config);
	size_t sndhwm_alarms_size = sizeof(sndhwm_alarms);
	size_t linger_size = sizeof(linger);
	size_t sndhwm_logging_size = sizeof(sndhwm_logging);

	if(zmq_context == NULL){
		zmq_context = zmq_ctx_new();
	}
    mon_publisher = zmq_socket(zmq_context, ZMQ_PUB);

    zmq_setsockopt(mon_publisher, ZMQ_SNDHWM, &sndhwm_mon_cmd_config, sndhwm_mon_cmd_size);
    zmq_setsockopt(mon_publisher, ZMQ_RCVHWM, &sndhwm_mon_cmd_config, sndhwm_mon_cmd_size);
    zmq_setsockopt (mon_publisher, ZMQ_LINGER, &linger, linger_size);
    rc = zmq_bind(mon_publisher, "tcp://*:5555");
	if (rc) {
		return rc;
	}

    alarm_publisher = zmq_socket(zmq_context, ZMQ_PUB);
    zmq_setsockopt(alarm_publisher, ZMQ_SNDHWM, &sndhwm_alarms, sndhwm_alarms_size);
    zmq_setsockopt(alarm_publisher, ZMQ_RCVHWM, &sndhwm_alarms, sndhwm_alarms_size);
    zmq_setsockopt (alarm_publisher, ZMQ_LINGER, &linger, linger_size);
    rc = zmq_bind(alarm_publisher, "tcp://*:5556");
	if (rc) {
		return rc;
	}

    cmd_router = zmq_socket(zmq_context, ZMQ_REP);
    zmq_setsockopt(cmd_router, ZMQ_SNDHWM, &sndhwm_mon_cmd_config, sndhwm_mon_cmd_size);
    zmq_setsockopt(cmd_router, ZMQ_RCVHWM, &sndhwm_mon_cmd_config, sndhwm_mon_cmd_size);
    zmq_setsockopt (cmd_router, ZMQ_LINGER, &linger, linger_size);
    rc = zmq_bind(cmd_router, "tcp://*:5557");
	if (rc) {
		return rc;
	}

	logging_publisher = zmq_socket(zmq_context, ZMQ_PUB);

    zmq_setsockopt(logging_publisher, ZMQ_SNDHWM, &sndhwm_logging, sndhwm_logging_size);
    zmq_setsockopt(logging_publisher, ZMQ_RCVHWM, &sndhwm_logging, sndhwm_logging_size);
    zmq_setsockopt (logging_publisher, ZMQ_LINGER, &linger, linger_size);
    rc = zmq_bind(logging_publisher, "tcp://*:5558");
	if (rc) {
		return rc;
	}

	config_router = zmq_socket(zmq_context, ZMQ_REP);
    zmq_setsockopt(config_router, ZMQ_SNDHWM, &sndhwm_mon_cmd_config, sndhwm_mon_cmd_size);
    zmq_setsockopt(config_router, ZMQ_RCVHWM, &sndhwm_mon_cmd_config, sndhwm_mon_cmd_size);
    zmq_setsockopt (config_router, ZMQ_LINGER, &linger, linger_size);
    rc = zmq_bind(config_router, "tcp://*:5559");
	if (rc) {
		return rc;
	}

	bypass_cmd_router = zmq_socket(zmq_context, ZMQ_REP);
    zmq_setsockopt(bypass_cmd_router, ZMQ_SNDHWM, &sndhwm_mon_cmd_config, sndhwm_mon_cmd_size);
    zmq_setsockopt(bypass_cmd_router, ZMQ_RCVHWM, &sndhwm_mon_cmd_config, sndhwm_mon_cmd_size);
    zmq_setsockopt (bypass_cmd_router, ZMQ_LINGER, &linger, linger_size);
    rc = zmq_bind(bypass_cmd_router, "tcp://*:5560");
	if (rc) {
		return rc;
	}

	return 0;
}

/**
 * Destroys ZMQ monitoring, command and alarms sockets and the context
 *
 *
 * @return 0 if succeeded to destroy ZMQ sockets. Returns errno depending on the function that failed
 */
int zmq_socket_destroy (){
	zmq_close(mon_publisher);

	zmq_close(alarm_publisher);

	zmq_close(cmd_router);

	zmq_close(logging_publisher);

	zmq_close(config_router);

	zmq_close(daq_readout_publisher);

	zmq_close(bypass_cmd_router);

	zmq_ctx_shutdown(zmq_context);

	zmq_ctx_term(zmq_context);

	zmq_context = NULL;

   return 0;
}
/** @} */
/************************** Hash Tables Functions ******************************/
/** @defgroup hash Hash Table function
 *  UtHash tables, which resemble to Python Dictionaries, are used to perform the translation between the command formats of the DPB, the HV/LV and the Digitizer.
 *  The key is the DPB command and the value is the corresponding HV, LV or Digitizer command.
 *  @{
 */

/**
* Populates the HV Hash table by giving two arrays of strings corresponding to key-value pairs.
*
* @param table_size length of the table
* @param keys array of strings with the ordered keys
* @param values array of string
*
* @return 0 always
*/
int populate_hv_hash_table(int table_size, const char **keys, const char **values) {
	struct cmd_uthash *s = NULL; 
	for(int i = 0 ; i < table_size ; i++){
		s = (struct cmd_uthash *) malloc(sizeof *s);
		strcpy(s->daq_word, keys[i]);
    	strcpy(s->board_word, values[i]);
		HASH_ADD_STR(hv_cmd_table, daq_word, s);  /* id: name of key field */
	}
	return 0;
}
/**
* Populates the LV Hash table by giving two arrays of strings corresponding to key-value pairs.
*
* @param table_size length of the table
* @param keys array of strings with the ordered keys
* @param values array of string
*
* @return 0 always
*/
int populate_lv_hash_table(int table_size, const char **keys, const char **values) {
	struct cmd_uthash *s = NULL;

	for(int i = 0 ; i < table_size ; i++){
		s = (struct cmd_uthash *) malloc(sizeof *s);
		strcpy(s->daq_word, keys[i]);
    	strcpy(s->board_word, values[i]);
		HASH_ADD_STR(lv_cmd_table, daq_word, s);  /* id: name of key field */
	}
	return 0;
}

/**
* Populates the Digitizer Hash table by giving one arrays of strings corresponding to key. Values are just increasing numbers
*
* @param table_size length of the table
* @param keys array of strings with the ordered keys
*
* @return 0 always
*/
int populate_dig_hash_table(int table_size, const char **keys) {
	struct dig_uthash *s = NULL;

	for(int i = 0 ; i < table_size ; i++){
		s = (struct dig_uthash *) malloc(sizeof *s);
		strcpy(s->dpb_words, keys[i]);
    	s->dig_cmd_num = i;
		HASH_ADD_STR(dig_cmd_table, dpb_words, s);  /* id: name of key field */
	}
	// Add SET ODSELN that does the same as the SET ODSEL command but with a different name for the DPB command
	s = (struct dig_uthash *) malloc(sizeof *s);
	strcpy(s->dpb_words, "SET ODSELN");
	s->dig_cmd_num = HKDIG_SET_OD_SEL_REG;
	HASH_ADD_STR(dig_cmd_table, dpb_words, s);  /* id: name of key field */
	return 0;
}

/**
 * Retrieves the board word associated with a given key from the HV Hash table.
 *
 * @param key The key to search for in the HV Hash table.
 * @param value A pointer to a buffer where the associated board word will be copied if the key is found.
 *
 * @return 0 if the key is found and the value is copied successfully, -EINVAL if the key is not found.
 */
int get_hv_hash_table_command(char *key, char *value) {
	struct cmd_uthash *s;
	HASH_FIND_STR(hv_cmd_table,key,s);
	if(s != NULL){
		strcpy(value,s->board_word);
		return 0;
	}
	else{
		return -EINVAL;
	}
}

/**
 * Retrieves the board word associated with a given key from the LV Hash table.
 *
 * @param key The key to search for in the LV Hash table.
 * @param value A pointer to a buffer where the associated board word will be copied if the key is found.
 *
 * @return 0 if the key is found and the value is copied successfully, -EINVAL if the key is not found.
 */
int get_lv_hash_table_command(char *key, char *value) {
	struct cmd_uthash *s;
	HASH_FIND_STR(lv_cmd_table,key,s);
	if(s != NULL){
		strcpy(value,s->board_word);
		return 0;
	}
	else{
		return -EINVAL;
	}
}

/**
 * Retrieves the digitizer command number associated with a given command from the Digitizer Hash table.
 *
 * @param cmd An array of strings representing the command to search for in the Digitizer Hash table.
 * @param value A pointer to an integer where the associated digitizer command number will be stored if the command is found.
 *
 * @return 0 if the command is found and the value is stored successfully, -EINVAL if the command is not found.
 */
int get_dig_hash_table_command(char **cmd, int *value) {
	struct dig_uthash *s;
	// Get Uthash table key
	char str_dpb_format[32];
	strcpy(str_dpb_format,cmd[0]);
	strcat(str_dpb_format," ");
	strcat(str_dpb_format,cmd[2]);

	// Find the Digitizer command ID in the Uthash table
	HASH_FIND_STR(dig_cmd_table,str_dpb_format,s);
	if(s != NULL){
		*value = s->dig_cmd_num;
		return 0;
	}
	else{ // Try with the special commands
		if(cmd[3] != NULL && (!strcmp(cmd[3],"ALL") || !strcmp(cmd[3],"ON") || !strcmp(cmd[3],"OFF"))){
			strcat(str_dpb_format," ");
			strcat(str_dpb_format,cmd[3]);
		}
		if(cmd[4] != NULL && (!strcmp(cmd[4],"ON") || !strcmp(cmd[4],"OFF"))){
			strcat(str_dpb_format," ");
			strcat(str_dpb_format,cmd[4]);
		}
		HASH_FIND_STR(dig_cmd_table,str_dpb_format,s);
		if(s != NULL){
			*value = s->dig_cmd_num;
			return 0;
		}
		else {
			return -EINVAL;
		}
	}
}

/**
* Helper function to detect an element inside an array
*
* @param inp element to be found in the list
* @param list list to be inspected
* @param listLen length of the list
*
* @return 1 if number found. -ENOENT if no number found
*/

int inList(int inp, int* list, int listLen) {
    int num_present = 0;
    for (int i = 0; i < listLen - 1; i++) {
        if (list[i] == inp) {
            num_present = 1;
            break;
        }
    }
    if(num_present)
    	return num_present;
    else
    	return -ENOENT;
}
/** @} */
/************************** Command handling functions ******************************/
/** @defgroup cmd Command handling Functions
 *  These functions implement the parsing and building of all the commands used in the DPB. DPB works with different sets of commands depending on the board it has to communicate with
 *  It can communicate within the DPB itself, HV, LV or Digitizers.
 *  @{
 */
#ifdef DAQ_MODE
/**
 * Builds the change callback for a slow control variable.
 *
 * ToolDAQFramework calls the change callback from SlowControlElement::SetValue with the
 * new value (not the variable name), with the element mutex locked and before storing
 * the value. Its return value is ignored and the reply sent to the client is the value.
 * Therefore:
 *  - the variable name is captured here and the command is built from name + value,
 *    without accessing sc_vars (see daq_find_struct);
 *  - errors are reported by throwing: SetValue then returns false, the value is not
 *    stored and the client receives "Error setting <name> to value: <value>".
 *
 * Calls made before the DAQ is ready (e.g. SetValue of the default values during
 * daq_init_sc_vars) are ignored, so that no command is sent to the hardware.
 *
 * @param name Name of the slow control variable
 *
 * @return Callback to register in sc_vars
 */
static std::function<std::string(const char*)> daq_sc_callback(const char *name){
	std::string sc_name(name);
	return [sc_name](const char *value) -> std::string {
		if(!daq_flag)
			return "DAQ not ready";
		char cmd[DAQ_CMD_MAX_LEN];
		if(daq_find_struct(sc_name.c_str(), value ? value : "", cmd) < 0){
			DEBUG_PRINTF_1("Slow control variable %s not found\n", sc_name.c_str());
			throw std::runtime_error("Slow control variable not found: " + sc_name);
		}
		std::string reply(command_parse(cmd));
		DEBUG_PRINTF_1("DAQ command %s reply: %s\n", cmd, reply.c_str());
		if(reply.compare(0, 5, "ERROR") == 0)
			throw std::runtime_error(reply);
		return reply;
	};
}

/**
 * Initializes the Slow Control (SC) variables for DAQ mode.
 *
 * This function adds various SC variables to the DAQ_Inter.sc_vars object based on the DAQ_chan_cmd_list configuration.
 * It handles different types of variables such as VARIABLE_TYPE, OPTIONS_TYPE, and BUTTONS_TYPE.
 *
 * @return 0 on success, or an error code on failure.
 */
int daq_init_sc_vars(){
	char cmd_string[64];

	DAQ_Inter->sc_vars.Add("DPB_Parameters",ToolFramework::INFO);
	int n;
	size_t var_N = DAQ_chan_cmd_list_size;
	for (n = 0 ; n < var_N ; n++){
		DEBUG_PRINTF_2("n iteration: %d\n",n);
		if(DAQ_chan_cmd_list[n].chan_or_env == ENV_PARAM){
			strcpy(cmd_string,DAQ_chan_cmd_list[n].name);
			DEBUG_PRINTF_2("cmd_string: %s\n",cmd_string);
			switch (DAQ_chan_cmd_list[n].type) {
				case VARIABLE_TYPE:
					DAQ_Inter->sc_vars.Add(cmd_string,ToolFramework::VARIABLE, daq_sc_callback(cmd_string));
					DAQ_Inter->sc_vars[cmd_string]->SetMin(DAQ_chan_cmd_list[n].min);
					DAQ_Inter->sc_vars[cmd_string]->SetMax(DAQ_chan_cmd_list[n].max);
					DAQ_Inter->sc_vars[cmd_string]->SetStep(DAQ_chan_cmd_list[n].step);
					DAQ_Inter->sc_vars[cmd_string]->SetValue(DAQ_chan_cmd_list[n].default_value);
					break;
				case OPTIONS_TYPE:{
					DAQ_Inter->sc_vars.Add(cmd_string,ToolFramework::OPTIONS, daq_sc_callback(cmd_string));
					std::string option1 = DAQ_chan_cmd_list[n].options[0];
					std::string option2 = DAQ_chan_cmd_list[n].options[1];
					DAQ_Inter->sc_vars[cmd_string]->AddOption(option1);
					DAQ_Inter->sc_vars[cmd_string]->AddOption(option2);
					DAQ_Inter->sc_vars[cmd_string]->SetValue(option1);
				}
				break;
				case BUTTONS_TYPE:
					DAQ_Inter->sc_vars.Add(cmd_string,ToolFramework::BUTTON, daq_sc_callback(cmd_string));
					DAQ_Inter->sc_vars[cmd_string]->SetValue(false);
				break;
			}
		}
		else{
			for(int i= 0; i < DAQ_chan_cmd_list[n].chan_n; i++){
				strcpy(cmd_string,DAQ_chan_cmd_list[n].name);
				char chan[16];
				sprintf(chan, "%d",i);
				strcat(cmd_string, "_");
				strcat(cmd_string,chan);
				DEBUG_PRINTF_2("cmd_string: %s\n",cmd_string);
				switch (DAQ_chan_cmd_list[n].type) {
					case VARIABLE_TYPE:
						DAQ_Inter->sc_vars.Add(cmd_string,ToolFramework::VARIABLE, daq_sc_callback(cmd_string));
						DAQ_Inter->sc_vars[cmd_string]->SetMin(DAQ_chan_cmd_list[n].min);
						DAQ_Inter->sc_vars[cmd_string]->SetMax(DAQ_chan_cmd_list[n].max);
						DAQ_Inter->sc_vars[cmd_string]->SetStep(DAQ_chan_cmd_list[n].step);
						DAQ_Inter->sc_vars[cmd_string]->SetValue(DAQ_chan_cmd_list[n].default_value);
						break;
					case OPTIONS_TYPE:{
						DAQ_Inter->sc_vars.Add(cmd_string,ToolFramework::OPTIONS, daq_sc_callback(cmd_string));
						std::string option1 = DAQ_chan_cmd_list[n].options[0];
						std::string option2 = DAQ_chan_cmd_list[n].options[1];
						DAQ_Inter->sc_vars[cmd_string]->AddOption(option1);
						DAQ_Inter->sc_vars[cmd_string]->AddOption(option2);
						DAQ_Inter->sc_vars[cmd_string]->SetValue(option1);
						break;
					}
					case BUTTONS_TYPE:
						DAQ_Inter->sc_vars.Add(cmd_string,ToolFramework::BUTTON, daq_sc_callback(cmd_string));
						DAQ_Inter->sc_vars[cmd_string]->SetValue(false);
					break;
				}
			}
		}
	}
	return 0;
}

/**
 * Builds the DPB command associated to a slow control variable.
 *
 * It does not access DAQ_Inter->sc_vars: since the ToolDAQFramework update, the change
 * callback is called from inside SlowControlElement::SetValue, with the element mutex
 * locked and before the new value is stored. Reading or writing the variable from here
 * would deadlock or return the previous value, so the new value is passed explicitly.
 *
 * @param key Name of the slow control variable (e.g. SET_DIG0_AURORARST or SET_DIG0_X_3)
 * @param value New value of the variable as received by the change callback
 * @param cmd Stores the built command (e.g. SET_DIG0_AURORARST or SET_DIG0_X_3_1500)
 *
 * @return Index in DAQ_chan_cmd_list if found, -EINVAL otherwise
 */
int daq_find_struct(const char *key, const char *value, char *cmd){
	size_t var_N = DAQ_chan_cmd_list_size;
	for (size_t n = 0 ; n < var_N ; n++){
		bool found = false;
		if(DAQ_chan_cmd_list[n].chan_or_env == CHAN_PARAM){
			for(int i= 0; i < DAQ_chan_cmd_list[n].chan_n && !found; i++){
				char cmd_string[64];
				snprintf(cmd_string, sizeof(cmd_string), "%s_%d", DAQ_chan_cmd_list[n].name, i);
				found = !strcmp(key,cmd_string);
			}
		}
		else{
			found = !strcmp(DAQ_chan_cmd_list[n].name,key);
		}
		if(!found)
			continue;

		switch(DAQ_chan_cmd_list[n].type){
			case VARIABLE_TYPE:
				// Variables are handled as integers by the DPB commands
				snprintf(cmd, DAQ_CMD_MAX_LEN, "%s_%d", key, (int) atof(value));
				break;
			case OPTIONS_TYPE:
				snprintf(cmd, DAQ_CMD_MAX_LEN, "%s_%s", key, value);
				break;
			case BUTTONS_TYPE:
				snprintf(cmd, DAQ_CMD_MAX_LEN, "%s", key);
				break;
			default:
				return -EINVAL;
		}
		DEBUG_PRINTF_1("DAQ command: %s\n",cmd);
		return (int) n;
	}
	return -EINVAL;
}

bool daq_stop_acquisition(){
	char *response;
	response = command_parse("SET_DPB_STATUS_DMA_OFF");
	if(strcmp(response,"OK") == 0){
		return true;
	}
	else{
		return false;
	}
}
#endif
/**
* Handles received command. This is the callback function given to libDAQInterface
* and is called each time a variable is modified to modify the hardware behaviour
*
* @param  key: string containing the name of the slow control variable.
*
* @return 0 if parameters OK and reports the event, if not returns negative integer.
*/
char* command_parse(const char *key){
	json_object *jobj;
	char *cmd[6];
	const char *serialized_json;
	int words_n;
	int rc;
	char buffer[256];
	char reply[256];
	// Set msg_id temporarily to 0
	int msg_id = 0;
	// Put the appropiate separator
	char separator[4];
	strcpy(separator,"_");

	// Copy const char key to variable
	#ifdef DAQ_MODE
		// Check Status of the App, if it is not ready, just return without doing nothing
		if(!daq_flag){
			msg_cmd = std::string("DAQ not ready");
			return const_cast<char*>(msg_cmd.c_str());
		}
	#endif
	// key is always a full command (e.g. SET_DIG0_AURORARST). In DAQ_MODE the slow control
	// callbacks build it from the variable name and value (see daq_sc_callback)
	snprintf(buffer, sizeof(buffer), "%s", key);
	// Split the command into words
	cmd[0] = strtok(buffer,separator);
	words_n = 0;
	while( cmd[words_n] != NULL ) {
		words_n++;
		cmd[words_n] = strtok(NULL, separator);
	}
	jobj = json_object_new_object();
	char buff[512];

	switch(words_n){
	case 5:
		json_object *jstr5;
		if(!strcmp(cmd[4],"ON") | !strcmp(cmd[4],"OFF")){
			jstr5 = json_object_new_string(cmd[4]);
		}
		else{
			float val = atof(cmd[4]);
			sprintf(buff, "%f", val);
			jstr5 = json_object_new_double_s((double) val,buff);
		}
	case 4:
		json_object *jstr4;
		jstr4 = json_object_new_string(cmd[3]);
	case 3: {
			json_object *jstr3 = json_object_new_string(cmd[2]);
			json_object *jstr2 = json_object_new_string(cmd[1]);
			json_object *jstr1 = json_object_new_string(cmd[0]);

			json_object_object_add(jobj,"operation", jstr1);
			json_object_object_add(jobj,"board", jstr2);
			json_object_object_add(jobj,"magnitude", jstr3);

			if(words_n>=4){
				json_object_object_add(jobj,"channel", jstr4);
			}
			else{
				json_object *jempty = json_object_new_string("");
				cmd[3] = nullptr;
				json_object_object_add(jobj,"channel", jempty);
			}
			if(words_n == 5){
				json_object_object_add(jobj,"write_value", jstr5);
			}
			else{
				json_object *jempty = json_object_new_string("");
				cmd[4] = nullptr;
				json_object_object_add(jobj,"write_value", jempty);
			}
		}
		break;
	default:
		break;
	}
	//Check JSON schema valid
	serialized_json = json_object_to_json_string(jobj);
	rc = json_schema_validate("JSONSchemaCommandRequest.json",serialized_json, "cmd_temp.json");
	if(rc){
		rc = command_status_response_json (msg_id,-EINCMD,reply);
	}
	else{
		char board_response[64];
		if(!strcmp(cmd[1],"LV")){
			// Implement CPU toggling of LV (Only SET command)
			if(!strcmp(cmd[2],"CPU")){
				int gpio_cpu_addr;
				int gpio_cpu_val;
				if(!strcmp(cmd[3],"MAIN")){
					gpio_cpu_addr = LV_MAIN_CPU_GPIO_OFFSET;
				}
				else{
					gpio_cpu_addr = LV_BACKUP_CPU_GPIO_OFFSET;
				}
				if(!strcmp(cmd[4],"ON")){
					gpio_cpu_val = 1;
				}
				else{
					gpio_cpu_val = 0;
				}
				write_GPIO(gpio_cpu_addr,gpio_cpu_val);
				command_status_response_json(msg_id,99,reply);
			}
			else if(!strcmp(cmd[2],"RS485")){
				if(!strcmp(cmd[0],"READ")){
					if(!strcmp(lv_rs485_driver,"/dev/ttyUL3")){
						strcpy(board_response, "MAIN");
					}
					else {
						strcpy(board_response, "BACKUP");
					}
					command_response_string_json(msg_id,board_response,reply);
				}
				else {
					if(!strcmp(cmd[3],"MAIN")){
						strcpy(lv_rs485_driver,"/dev/ttyUL3");
					}
					else{
						strcpy(lv_rs485_driver,"/dev/ttyUL4");
					}
					command_status_response_json(msg_id,99,reply);
				}
			}
			else if(lv_connected && hv_lv_used){	
				char board_dev[64];
				//Command conversion
				char hvlvcmd[64];  
				strcpy(hvlvcmd,"$BD:0,$CMD:");
				rc = hv_lv_command_translation(hvlvcmd, cmd, words_n);
				//RS485 communication
				rc = hv_lv_command_handling(lv_rs485_driver,hvlvcmd, board_response);
				// Generate the JSON message depending on reading or setting
				rc = hv_lv_command_response(board_response,reply,msg_id,cmd);
			}
			else{
				strcpy(board_response,"ERROR: LV Board not connected");
				rc = hv_lv_command_response(board_response,reply,msg_id,cmd);
			}
		}
		else if(!strcmp(cmd[1],"HV")){
			// Implement CPU toggling of HV (only SET command)
			if(!strcmp(cmd[2],"CPU")){
				int gpio_cpu_addr;
				int gpio_cpu_val;
				if(!strcmp(cmd[3],"MAIN")){
					gpio_cpu_addr = HV_MAIN_CPU_GPIO_OFFSET;
				}
				else{
					gpio_cpu_addr = HV_BACKUP_CPU_GPIO_OFFSET;
				}
				if(!strcmp(cmd[4],"ON")){
					gpio_cpu_val = 1;
				}
				else{
					gpio_cpu_val = 0;
				}
				write_GPIO(gpio_cpu_addr,gpio_cpu_val);
				command_status_response_json (msg_id,99,reply);
			}
			else if(!strcmp(cmd[2],"RS485")){
				if(!strcmp(cmd[0],"READ")){
					if(!strcmp(hv_rs485_driver,"/dev/ttyUL3")){
						strcpy(board_response, "MAIN");
					}
					else {
						strcpy(board_response, "BACKUP");
					}
					command_response_string_json(msg_id,board_response,reply);
				}
				else {
					if(!strcmp(cmd[3],"MAIN")){
						strcpy(hv_rs485_driver,"/dev/ttyUL3");
					}
					else{
						strcpy(hv_rs485_driver,"/dev/ttyUL4");
					}
					command_status_response_json(msg_id,99,reply);
				}
			}
			else if(hv_connected && hv_lv_used){
				//Command conversion
				char hvlvcmd[64];  
				strcpy(hvlvcmd,"$BD:1,$CMD:");
				rc = hv_lv_command_translation(hvlvcmd, cmd, words_n);
				if(rc){
					DEBUG_PRINTF_1("HV/LV Command not valid \n");
					strcpy(board_response,"ERROR: READ operation not successful");
					command_response_string_json(msg_id,board_response,reply);
				}
				else{
				//RS485 communication
				rc = hv_lv_command_handling(hv_rs485_driver,hvlvcmd, board_response);
				// Generate the JSON message depending on reading or setting
				rc = hv_lv_command_response(board_response,reply,msg_id,cmd);
				}
			}
			else{
				strcpy(board_response,"ERROR: HV board not connected");
				command_response_string_json(msg_id,board_response,reply);
			}
		}
		else if(!strcmp(cmd[1],"DIG0")){ //Digitizer 0
			if(cmd[3] != NULL && !strcmp(cmd[3],"AUR0")){
				//read_GPIO(DIG0_MAIN_AURORA_LINK,&aurora_status);
				if(!strcmp(cmd[0],"READ")){
					command_status_response_json(msg_id,dig0_aurora_main_val,reply);
				}
				else if(!strcmp(cmd[0],"SET")){
					rc = write_GPIO(DIG0_LINK_SEL,0);
					if(!rc){
						command_status_response_json(msg_id,99,reply);
					}
					else{
						command_status_response_json(msg_id,-ERRSET,reply);
					}
				}
			}
			else if(cmd[3] != NULL && !strcmp(cmd[3],"AUR1")){
				//read_GPIO(DIG0_BACKUP_AURORA_LINK,&aurora_status);
				if(!strcmp(cmd[0],"READ")){
					command_status_response_json(msg_id,dig0_aurora_backup_val,reply);
				}
				else if(!strcmp(cmd[0],"SET")){
					rc = write_GPIO(DIG0_LINK_SEL,1);
					if(!rc){
						command_status_response_json(msg_id,99,reply);
					}
					else{
						command_status_response_json(msg_id,-ERRSET,reply);
					}
				}
			}		
			else {
				char board_response[64];
				if(dig0_connected && dig0_used){
					char digcmd[32];
					//Command conversion
					rc = dig_command_translation(digcmd, cmd, words_n);
					if(rc){
						DEBUG_PRINTF_1("DIG0 Command not valid \n");
						strcpy(board_response,"ERROR: DIG0 operation not successful");
						command_response_string_json(msg_id,board_response,reply);
					}
					else{
						//Serial Port Communication
						rc = dig_command_handling(DIGITIZER_0, digcmd, board_response);
						// Generate the JSON message depending on reading or setting
						rc = dig_command_response(board_response,reply,msg_id,cmd);
					}
				}
				else{
					char board_response_nc[64];
					strcpy(board_response_nc,"ERROR: Digitizer 0 not connected");
					command_response_string_json(msg_id,board_response_nc,reply);
				}

			}
		}
		else if(!strcmp(cmd[1],"DIG1")){ //Digitizer 1
			if(cmd[3] != NULL && !strcmp(cmd[3],"AUR0")){
				//read_GPIO(DIG1_MAIN_AURORA_LINK,&aurora_status);
				if(!strcmp(cmd[0],"READ")){
					command_status_response_json(msg_id,dig1_aurora_main_val,reply);
				}
				else if(!strcmp(cmd[0],"SET")){
					rc = write_GPIO(DIG1_LINK_SEL,0);
					if(!rc){
						command_status_response_json(msg_id,99,reply);
					}
					else{
						command_status_response_json(msg_id,-ERRSET,reply);
					}
				}
			}
			else if(cmd[3] != NULL && !strcmp(cmd[3],"AUR1")){
				//read_GPIO(DIG1_BACKUP_AURORA_LINK,&aurora_status);
				if(!strcmp(cmd[0],"READ")){
					command_status_response_json(msg_id,dig1_aurora_backup_val,reply);
				}
				else if(!strcmp(cmd[0],"SET")){
					rc = write_GPIO(DIG1_LINK_SEL,1);
					if(!rc){
						command_status_response_json(msg_id,99,reply);
					}
					else{
						command_status_response_json(msg_id,-ERRSET,reply);
					}
				}
			}		
			else {
				char board_response[64];
				if(dig1_connected && dig1_used){
					char digcmd[32];
					//Command conversion
					rc = dig_command_translation(digcmd, cmd, words_n);
					if(rc){
						DEBUG_PRINTF_1("DIG1 Command not valid \n");
						strcpy(board_response,"ERROR: DIG1 operation not successful");
						command_response_string_json(msg_id,board_response,reply);
					}
					else{
						//Serial Port Communication
						rc = dig_command_handling(DIGITIZER_1, digcmd, board_response);
						// Generate the JSON message depending on reading or setting
						rc = dig_command_response(board_response,reply,msg_id,cmd);
					}
				}
				else{
					char board_response_nc[64];
					strcpy(board_response_nc,"ERROR: Digitizer 1 not connected");
					command_response_string_json(msg_id,board_response_nc,reply);
				}
			}
		}
		else{ //DPB
			rc = dpb_command_handling(&data,cmd,msg_id,reply);
		}
	}
	// Free JSON objects after using them
	json_object_put(jobj);
	// For DAQ, we are only interested in the msg_value
	#ifdef DAQ_MODE
		json_object * jcmd;
		json_object * jmsg = json_tokener_parse(reply);
		json_object_object_get_ex(jmsg, "msg_value", &jcmd);
		msg_cmd = std::string(json_object_get_string(jcmd));
		json_object_put(jmsg);
		return const_cast<char*>(msg_cmd.c_str());
	#else
		msg_cmd = std::string(reply);
		return const_cast<char*>(msg_cmd.c_str());
	#endif
}
/**
* Handles received DPB command
*
* @param  data: DPB_I2cSensors Struct that contains I2C devices
* @param cmd Segmented command
* @param msg_id Unique identifier of the received JSON command request message
* @param cmd_reply Stores command JSON reply to send it
*
* @return 0 if parameters OK and reports the event, if not returns negative integer.
*/
int dpb_command_handling(struct DPB_I2cSensors *data, char **cmd, int msg_id,char *cmd_reply){

	regex_t r1;
	int reg_exp;
	int rc = -1;
	int bool_set;
	int bool_read[1];
	int ams_chan[1];
	int chan ;
	float val_read[1];
	float ina3221_read[3];

	reg_exp = regcomp(&r1, "SFP.*", 0);
	reg_exp = regexec(&r1, cmd[3], 0, NULL, 0);
	if(reg_exp == 0){  //SFP
			char *sfp_num_str = strtok(cmd[3],"SFP");
			int sfp_num = atoi(sfp_num_str);

			if(strcmp(cmd[2],"STATUS") == 0){
				if(strcmp(cmd[0],"READ") == 0){
					rc = read_GPIO(SFP0_RX_LOS+(sfp_num*4),bool_read);
					if(rc){
						rc = command_status_response_json (msg_id,-ERRREAD,cmd_reply);
						goto end;
					}
					if(bool_read[0]){
						bool_read[0] = 0;
					}
					else{
						bool_read[0] = 1;
					}
					rc = command_status_response_json (msg_id,bool_read[0],cmd_reply);
					goto end;
				}
				else{
					bool_set=((strcmp(cmd[4],"ON") == 0)?(1):(0));
					sem_wait(&sem_sfp_switch);
					//Set GPIO
					rc = write_GPIO(SFP0_PWR_ENA+sfp_num,bool_set);
					if(rc){
						rc = command_status_response_json (msg_id,-ERRSET,cmd_reply);
						goto end;
					}
					rc = command_status_response_json (msg_id,99,cmd_reply);
					//Update sfp_switch_flag
					sfp_switch_on[sfp_num] = bool_set;
					usleep(500000);
					sem_post(&sem_sfp_switch);
					goto end;
				}
			}
			if(strcmp(cmd[2],"VOLT") == 0){
				if(strcmp(cmd[0],"READ") == 0){
					rc = sfp_avago_read_voltage(data,sfp_num,val_read);
					if(rc){
						rc = command_status_response_json (msg_id,-ERRREAD,cmd_reply);
						goto end;
					}
					rc = command_response_json (msg_id,val_read[0],cmd_reply);
					goto end;
				}
			}
			if(strcmp(cmd[2],"CURR") == 0){
				if(strcmp(cmd[0],"READ") == 0){
					rc = ina3221_get_current(data,(sfp_num/3),ina3221_read);
					if(rc){
						rc = command_status_response_json (msg_id,-ERRREAD,cmd_reply);
						goto end;
					}
					val_read[0] = ina3221_read[sfp_num%3];
					rc = command_response_json (msg_id,val_read[0],cmd_reply);
					goto end;
				}
				else{
					rc = ina3221_set_limits(data,(sfp_num/3),sfp_num%3,1,atof(cmd[4]));
					if(rc){
						rc = command_status_response_json (msg_id,-ERRSET,cmd_reply);
						goto end;
					}
					rc = command_status_response_json (msg_id,99,cmd_reply);
					goto end;
				}
			}
			if(strcmp(cmd[2],"TEMP") == 0){
				if(strcmp(cmd[0],"READ") == 0){
					rc = sfp_avago_read_temperature(data,sfp_num,val_read);
					if(rc){
						rc = command_status_response_json (msg_id,-ERRREAD,cmd_reply);
						goto end;
					}
					rc = command_response_json (msg_id,val_read[0],cmd_reply);
					goto end;
				}
			}
			if(strcmp(cmd[2],"RXPWR") == 0){
				if(strcmp(cmd[0],"READ") == 0){
					rc = sfp_avago_read_rx_av_optical_pwr(data,sfp_num,val_read);
					if(rc){
						rc = command_status_response_json (msg_id,-ERRREAD,cmd_reply);
						goto end;
					}
					rc = command_response_json (msg_id,val_read[0],cmd_reply);
					goto end;
				}
			}
			if(strcmp(cmd[2],"TXPWR") == 0){
				if(strcmp(cmd[0],"READ") == 0){
					rc = sfp_avago_read_tx_av_optical_pwr(data,sfp_num,val_read);
					if(rc){
						rc = command_status_response_json (msg_id,-ERRREAD,cmd_reply);
						goto end;
					}
					rc = command_response_json (msg_id,val_read[0],cmd_reply);
					goto end;
				}
			}
		}
		else{
			if(strcmp(cmd[2],"DEBUGLVL")==0){
				debug_flag = atoi(cmd[3]);
				if(debug_flag < 0 || debug_flag > 3){
					rc = command_status_response_json (msg_id,-EINVAL,cmd_reply);
					goto end;
				}
				rc = command_status_response_json (msg_id,99,cmd_reply);
				LOG_PRINTF("DEBUG LEVEL SET TO %d \n",debug_flag);
				goto end;
			}
			if(strcmp(cmd[2],"RMON")==0){
				if(strcmp(cmd[0],"SET") == 0){
					if(strcmp(cmd[3],"RUN") == 0) {
						rc = write_uio(REG_RMON_CONFIG_START,0x8000);
						if(rc){
							rc = command_status_response_json (msg_id,-ERRSET,cmd_reply);
							goto end;
						}
						rc = write_uio(REG_RMON_CONFIG_START,0x0000);
						if(rc){
							rc = command_status_response_json (msg_id,-ERRSET,cmd_reply);
							goto end;
						}
						rc = command_status_response_json (msg_id,99,cmd_reply);
						goto end;
					}
					else if(strcmp(cmd[3],"TIMEBASE") == 0){
						uint32_t new_time_base = strtoul(cmd[4], NULL, 0);
						// Avoid Divide by zero
						if(new_time_base == 0){
							rc = command_status_response_json (msg_id,-EINVAL,cmd_reply);
							goto end;
						}
						rc = write_uio(REG_RMON_CONFIG_TIMEBASE,new_time_base);
						if(rc){
							rc = command_status_response_json (msg_id,-ERRSET,cmd_reply);
							goto end;
						}
						rc = command_status_response_json (msg_id,99,cmd_reply);
						goto end;
					}
					else {
						rc = command_status_response_json (msg_id,-ERRSET,cmd_reply);
						goto end;
					}
				}
				else{
					uint32_t rmon_val;
					uint16_t time_base;
					char rmon_str[16];
					if(strcmp(cmd[3],"DIG0") == 0){
						rc = read_uio(REG_RMON_DIG0,&rmon_val);
					}
					else if(strcmp(cmd[3],"DIG1") == 0){
						rc = read_uio(REG_RMON_DIG1,&rmon_val);
					}
					else if(strcmp(cmd[3],"DIG0MUX") == 0){
						rc = read_uio(REG_RMON_DIG0_MUX,&rmon_val);
					}
					else if(strcmp(cmd[3],"DIG1MUX") == 0){
						rc = read_uio(REG_RMON_DIG1_MUX,&rmon_val);
					}
					else if(strcmp(cmd[3],"DMASOURCE") == 0){
						rc = read_uio(REG_RMON_DMA_SOURCE,&rmon_val);
					}
					else if(strcmp(cmd[3],"DMA") == 0){
						rc = read_uio(REG_RMON_DMA,&rmon_val);
					}
					else {
						rc = command_status_response_json (msg_id,-ERRREAD,cmd_reply);
						goto end;
					}
					if(rc){
						rc = command_status_response_json (msg_id,-ERRREAD,cmd_reply);
						goto end;
					}
					// Compute value in Hz using timebase in 10ms units
					rc = read_uio(REG_RMON_CONFIG_TIMEBASE,&time_base);
					if(rc){
						rc = command_status_response_json (msg_id,-ERRSET,cmd_reply);
						goto end;
					}
					if(time_base == 0){
						rc = command_status_response_json (msg_id,-ERRREAD,cmd_reply);
						goto end;
					}
					rmon_val = rmon_val * (100 / time_base);
					snprintf(rmon_str, sizeof(rmon_str), "%u", rmon_val);
					rc = command_response_string_json(msg_id,rmon_str,cmd_reply);
					goto end;
				}
			}
			if(strcmp(cmd[2],"DMAPKT")==0){
				uint32_t dma_packet_size;
				char dma_pkt_size_str[16];
				if(strcmp(cmd[0],"READ") == 0){
					rc = read_uio(REG_DMA_BUF_SIZE,&dma_packet_size);
					if(rc){
						rc = command_status_response_json (msg_id,-ERRREAD,cmd_reply);
						goto end;
					}
					// Add 1 to include last word and get only the 16 LSBs
					dma_packet_size = (dma_packet_size + 1) & 0xFFFF;
					snprintf(dma_pkt_size_str, sizeof(dma_pkt_size_str), "%u", dma_packet_size);
					rc = command_response_string_json(msg_id,dma_pkt_size_str,cmd_reply);
					goto end;
				}
				else{
					dma_packet_size = atoi(cmd[3]);
					if(dma_packet_size < 1 || dma_packet_size > 32768){
						rc = command_status_response_json(msg_id,-ERRSET,cmd_reply);
						goto end;
					}
					// Substract 1 to match internal representation and set also the MSB to 1.
					dma_packet_size = (dma_packet_size - 1) | 0x80000000;
					rc = write_uio(REG_DMA_BUF_SIZE,dma_packet_size);
					if(rc){
						rc = command_status_response_json (msg_id,-ERRSET,cmd_reply);
						goto end;
					}
					rc = command_status_response_json(msg_id,99,cmd_reply);
					goto end;
				}
			}
			if(strcmp(cmd[2],"STATUS")==0){
				if(strcmp(cmd[3],"DMA") == 0){
					if(strcmp(cmd[0],"READ") == 0){
						rc = command_status_response_json (msg_id,dma_flag,cmd_reply);
						goto end;
					}
					else{
						char dma_message[32];
						char topic[32];
						bool_set=((strcmp(cmd[4],"ON") == 0)?(1):(0));
						dma_flag = bool_set;
						strcpy(topic,"control");
						if(dma_flag){
							strcpy(dma_message,"start");
						}
						else{
							strcpy(dma_message,"pause");
						}
						rc = zmq_send(daq_readout_publisher,topic,strlen(topic),ZMQ_SNDMORE);
						if(rc < 0){
							LOG_PRINTF("Error sending DMA START message to DAQ Readout\n");
							rc = command_status_response_json(msg_id,-ERRSET,cmd_reply);
						}
						rc = zmq_send(daq_readout_publisher,dma_message,strlen(dma_message),0);
						if(rc < 0){
							LOG_PRINTF("Error sending DMA START message to DAQ Readout\n");
							rc = command_status_response_json(msg_id,-ERRSET,cmd_reply);
						}
						else {
							rc = command_status_response_json(msg_id,99,cmd_reply);
							goto end;
						}
					}
				}
			}

			if(strcmp(cmd[2],"DMASOURCE") == 0){
				char dma_source_str[16];
				if(strcmp(cmd[0],"READ") == 0){
					strcpy(dma_source_str,(dma_source_flag)?"DIG":"COUNTER");
					rc = command_response_string_json(msg_id,dma_source_str,cmd_reply);
					goto end;
				}
				else{
					if(strcmp(cmd[3],"DIG") == 0){
						dma_source_flag = 1;
					}
					else if(strcmp(cmd[3],"COUNTER") == 0){
						dma_source_flag = 0;
					}
					else {
						rc = command_status_response_json(msg_id,-EINVAL,cmd_reply);
						goto end;
					}
					write_GPIO(DMA_SOURCE,dma_source_flag);
					rc = command_status_response_json (msg_id,99,cmd_reply);
					goto end;
				}
			}

			if(strcmp(cmd[2],"SNUM") == 0){
				if(strcmp(cmd[0],"READ") == 0){
					rc = command_response_string_json (msg_id,dpb_sn,cmd_reply);
					goto end;
				}
			}

			if(strcmp(cmd[2],"MULTIBOOTREG") == 0){
				if(strcmp(cmd[0],"READ") == 0){
					char multiboot_reg_str[12];
					snprintf(multiboot_reg_str, sizeof(multiboot_reg_str), "0x%08X", dpb_multiboot_reg);
					rc = command_response_string_json(msg_id,multiboot_reg_str,cmd_reply);
					goto end;
				}
			}

			if(strcmp(cmd[2],"STATUS") == 0){
				if(strcmp(cmd[0],"READ") == 0){
					if(strcmp(cmd[3],"ETH0") == 0){
						rc = eth_link_status("eth0",bool_read);
						if(rc){
							rc = command_status_response_json (msg_id,-ERRREAD,cmd_reply);
							goto end;
						}
						rc = command_status_response_json (msg_id,bool_read[0],cmd_reply);
						goto end;
					}
					else {
						rc = eth_link_status("eth1",bool_read);
						if(rc){
							rc = command_status_response_json (msg_id,-ERRREAD,cmd_reply);
							goto end;
						}
						rc = command_status_response_json (msg_id,bool_read[0],cmd_reply);
						goto end;
					}
				}
				else{
					bool_set=((strcmp(cmd[4],"ON") == 0)?(1):(0));
					rc = eth_link_status_config(cmd[3], bool_set);
					if(rc){
						rc = command_status_response_json (msg_id,-ERRSET,cmd_reply);
						goto end;
					}
					rc = command_status_response_json (msg_id,99,cmd_reply);
					goto end;
				}
			}
			if(strcmp(cmd[2],"ETHSLAVE") == 0){
				if(strcmp(cmd[0],"READ") == 0){
					char active_slave[32];
					rc = eth_slave_status(active_slave);
					if(rc){
						rc = command_status_response_json (msg_id,-ERRREAD,cmd_reply);
						goto end;
					}
					rc = command_response_string_json(msg_id,active_slave,cmd_reply);
					goto end;
				}
				else{
					rc = eth_slave_select_config(cmd[3]);
					if(rc){
						rc = command_status_response_json (msg_id,-ERRSET,cmd_reply);
						goto end;
					}
					rc = command_status_response_json (msg_id,99,cmd_reply);
					goto end;
				}
			}
			if(strcmp(cmd[2],"PLLLOCK") == 0){
				//rc = poll_GPIO(pll_locked_fd,PLL_LOL_N,bool_read);
				// if(rc){
				// 	rc = command_status_response_json (msg_id,-ERRREAD,cmd_reply);
				// 	goto end;
				// }
				rc = command_status_response_json (msg_id,pll_locked_val,cmd_reply);
				goto end;
			}
			if(strcmp(cmd[2],"TDMLOCK") == 0){
				//rc = poll_GPIO(pll_locked_fd,PLL_LOL_N,bool_read);
				// if(rc){
				// 	rc = command_status_response_json (msg_id,-ERRREAD,cmd_reply);
				// 	goto end;
				// }
				rc = command_status_response_json (msg_id,tdm_locked_val,cmd_reply);
				goto end;
			}
			if(!strcmp(cmd[2],"TDMLINK")){
				if(!strcmp(cmd[0],"READ")){
					uint8_t tdm_active_link = -1;
					char tdm_active_link_str[12];
					rc = read_uio(REG_TIMING_LINK_SWITCH,&tdm_active_link);
					if(rc){
						rc = command_status_response_json (msg_id,-ERRREAD,cmd_reply);
						goto end;
					}
					if(tdm_active_link){
						strcpy(tdm_active_link_str,"BACKUP");
					}
					else {
						strcpy(tdm_active_link_str,"MAIN");
					}
					command_response_string_json(msg_id,tdm_active_link_str,cmd_reply);
					goto end;
				}
				else if(!strcmp(cmd[0],"SET")){
					if(!strcmp(cmd[3],"MAIN")){
						rc = write_uio(REG_TIMING_LINK_SWITCH,0);
						if(rc){
							rc = command_status_response_json (msg_id,-ERRSET,cmd_reply);
							goto end;
						}
					}
					else if(!strcmp(cmd[3],"BACKUP")){
						rc = write_uio(REG_TIMING_LINK_SWITCH,1);
						if(rc){
							rc = command_status_response_json (msg_id,-ERRSET,cmd_reply);
							goto end;
						}
					}
					else{
						rc = command_status_response_json (msg_id,-EINVAL,cmd_reply);
						goto end;
					}
					rc = command_status_response_json (msg_id,99,cmd_reply);
					goto end;
				}
			}

			if(!strcmp(cmd[2],"TDMTX")){
				uint8_t tdm_tx_status = -1;
				if(!strcmp(cmd[0],"READ")){
					if(!strcmp(cmd[3],"MAIN")){
						rc = read_uio(REG_TIMING_MGT_MAIN_SWITCH,&tdm_tx_status);
					}
					else if(!strcmp(cmd[3],"BACKUP")){
						rc = read_uio(REG_TIMING_MGT_BACKUP_SWITCH,&tdm_tx_status);
					}
					else{
						rc = command_status_response_json (msg_id,-EINVAL,cmd_reply);
						goto end;
					}
					if(rc){
						rc = command_status_response_json (msg_id,-ERRREAD,cmd_reply);
						goto end;
					}
					rc = command_status_response_json (msg_id,!(tdm_tx_status & 0x2),cmd_reply);
					goto end;
				}
				else if(!strcmp(cmd[0],"SET")){
					bool_set=((strcmp(cmd[4],"ON") == 0)?(0):(1));
					if(!strcmp(cmd[3],"MAIN")){
						rc = read_uio(REG_TIMING_MGT_MAIN_SWITCH,&tdm_tx_status);
						if(rc){
							rc = command_status_response_json (msg_id,-ERRSET,cmd_reply);
							goto end;
						}
						tdm_tx_status &= 0x1;
						tdm_tx_status |= (bool_set << 1); //TDM TX is bit 1
						rc = write_uio(REG_TIMING_MGT_MAIN_SWITCH,tdm_tx_status);
						if(rc){
							rc = command_status_response_json (msg_id,-ERRSET,cmd_reply);
							goto end;
						}
					}
					else if(!strcmp(cmd[3],"BACKUP")){
						rc = read_uio(REG_TIMING_MGT_BACKUP_SWITCH,&tdm_tx_status);
						if(rc){
							rc = command_status_response_json (msg_id,-ERRSET,cmd_reply);
							goto end;
						}
						tdm_tx_status &= 0x1;
						tdm_tx_status |= (bool_set << 1); //TDM TX is bit 1
						rc = write_uio(REG_TIMING_MGT_BACKUP_SWITCH,tdm_tx_status);
						if(rc){
							rc = command_status_response_json (msg_id,-ERRSET,cmd_reply);
							goto end;
						}
					}
					else{
						rc = command_status_response_json (msg_id,-EINVAL,cmd_reply);
						goto end;
					}
					rc = command_status_response_json (msg_id,99,cmd_reply);
					goto end;
				}
			}

			if(!strcmp(cmd[2],"TDMRX")){
				uint8_t tdm_rx_status = -1;
				if(!strcmp(cmd[0],"READ")){
					if(!strcmp(cmd[3],"MAIN")){
						rc = read_uio(REG_TIMING_MGT_MAIN_SWITCH,&tdm_rx_status);
					}
					else if(!strcmp(cmd[3],"BACKUP")){
						rc = read_uio(REG_TIMING_MGT_BACKUP_SWITCH,&tdm_rx_status);
					}
					else{
						rc = command_status_response_json (msg_id,-EINVAL,cmd_reply);
						goto end;
					}
					if(rc){
						rc = command_status_response_json (msg_id,-ERRREAD,cmd_reply);
						goto end;
					}
					rc = command_status_response_json (msg_id,!(tdm_rx_status & 0x1),cmd_reply);
					goto end;
				}
				else if(!strcmp(cmd[0],"SET")){
					bool_set=((strcmp(cmd[4],"ON") == 0)?(0):(1));
					if(!strcmp(cmd[3],"MAIN")){
						rc = read_uio(REG_TIMING_MGT_MAIN_SWITCH,&tdm_rx_status);
						if(rc){
							rc = command_status_response_json (msg_id,-ERRSET,cmd_reply);
							goto end;
						}
						tdm_rx_status &= 0x2;
						tdm_rx_status |= bool_set; //TDM RX is bit 0
						rc = write_uio(REG_TIMING_MGT_MAIN_SWITCH,tdm_rx_status);
						if(rc){
							rc = command_status_response_json (msg_id,-ERRSET,cmd_reply);
							goto end;
						}
					}
					else if(!strcmp(cmd[3],"BACKUP")){
						rc = read_uio(REG_TIMING_MGT_BACKUP_SWITCH,&tdm_rx_status);
						if(rc){
							rc = command_status_response_json (msg_id,-ERRSET,cmd_reply);
							goto end;
						}
						tdm_rx_status &= 0x2;
						tdm_rx_status |=  bool_set; //TDM RX is bit 0
						rc = write_uio(REG_TIMING_MGT_BACKUP_SWITCH,tdm_rx_status);
						if(rc){
							rc = command_status_response_json (msg_id,-ERRSET,cmd_reply);
							goto end;
						}
					}
					else{
						rc = command_status_response_json (msg_id,-EINVAL,cmd_reply);
						goto end;
					}
					rc = command_status_response_json (msg_id,99,cmd_reply);
					goto end;
				}
			}

			if(strcmp(cmd[2],"VOLT") == 0){
				if(strcmp(cmd[0],"READ") == 0){
					if(strcmp(cmd[3],"FPDCPU") == 0){
						ams_chan[0] = 10;
						rc = xlnx_ams_read_volt(ams_chan,1,val_read);
						if(rc){
							rc = command_status_response_json (msg_id,-ERRREAD,cmd_reply);
							goto end;
						}
						rc = command_response_json (msg_id,val_read[0],cmd_reply);
						goto end;
					}
					else if(strcmp(cmd[3],"LPDCPU") == 0){
						ams_chan[0] = 9;
						rc = xlnx_ams_read_volt(ams_chan,1,val_read);
						if(rc){
							rc = command_status_response_json (msg_id,-ERRREAD,cmd_reply);
							goto end;
						}
						rc = command_response_json (msg_id,val_read[0],cmd_reply);
						goto end;
					}
					else{
						chan = ((strcmp(cmd[3],"12V") == 0)) ? 0 : ((strcmp(cmd[3],"3V3") == 0)) ? 1 : 2;
						rc = ina3221_get_voltage(data,2,ina3221_read);
						if(rc){
							rc = command_status_response_json (msg_id,-ERRREAD,cmd_reply);
							goto end;
						}
						val_read[0] = ((strcmp(cmd[3],"12V") == 0))? ina3221_read[0] :((strcmp(cmd[3],"3V3") == 0))? ina3221_read[1] :ina3221_read[2];
						rc = command_response_json (msg_id,val_read[0],cmd_reply);
						goto end;
					}
				}
				else{
					if(strcmp(cmd[3],"FPDCPU") == 0){
						rc = xlnx_ams_set_limits(10,"rising","voltage",atof(cmd[4]));
						if(rc){
							rc = command_status_response_json (msg_id,-ERRSET,cmd_reply);
							goto end;
						}
						rc = command_status_response_json (msg_id,99,cmd_reply);
						goto end;
					}
					else if(strcmp(cmd[3],"LPDCPU") == 0){
						rc = xlnx_ams_set_limits(9,"rising","voltage",atof(cmd[4]));
						if(rc){
							rc = command_status_response_json (msg_id,-ERRSET,cmd_reply);
							goto end;
						}
						rc = command_status_response_json (msg_id,99,cmd_reply);
						goto end;
					}
				}
			}
			if(strcmp(cmd[2],"CURR") == 0){
				if(strcmp(cmd[0],"READ") == 0){
					rc = ina3221_get_current(data,2,ina3221_read);
					if(rc){
						rc = command_status_response_json (msg_id,-ERRREAD,cmd_reply);
						goto end;
					}
					val_read[0] = ((strcmp(cmd[3],"12V") == 0))? ina3221_read[0] :((strcmp(cmd[3],"3V3") == 0))? ina3221_read[1] :ina3221_read[2];
					rc = command_response_json (msg_id,val_read[0],cmd_reply);
					goto end;
				}
				else{
					chan = ((strcmp(cmd[3],"12V") == 0)) ? 0 : ((strcmp(cmd[3],"3V3") == 0)) ? 1 : 2;
					rc = ina3221_set_limits(data,2,chan,1,atof(cmd[4]));
					if(rc){
						rc = command_status_response_json (msg_id,-ERRSET,cmd_reply);
						goto end;
					}
					rc = command_status_response_json (msg_id,99,cmd_reply);
					goto end;
				}
			}
			if(strcmp(cmd[2],"TEMP") == 0){
				if(strcmp(cmd[0],"READ") == 0){
					if(strcmp(cmd[3],"FPDCPU") == 0){
						ams_chan[0] = 8;
						rc = xlnx_ams_read_temp(ams_chan,1,val_read);
						if(rc){
							rc = command_status_response_json (msg_id,-ERRREAD,cmd_reply);
							goto end;
						}
						rc = command_response_json (msg_id,val_read[0],cmd_reply);
						goto end;
					}
					else if(strcmp(cmd[3],"LPDCPU") == 0){
						ams_chan[0] = 7;
						rc = xlnx_ams_read_temp(ams_chan,1,val_read);
						if(rc){
							rc = command_status_response_json (msg_id,-ERRREAD,cmd_reply);
							goto end;
						}
						rc = command_response_json (msg_id,val_read[0],cmd_reply);
						goto end;
					}
					else if(strcmp(cmd[3],"FPGA") == 0){
						ams_chan[0] = 20;
						rc = xlnx_ams_read_temp(ams_chan,1,val_read);
						if(rc){
							rc = command_status_response_json (msg_id,-ERRREAD,cmd_reply);
							goto end;
						}
						rc = command_response_json (msg_id,val_read[0],cmd_reply);
						goto end;
					}
					else{
						rc = mcp9844_read_temperature(data,val_read);
						if(rc){
							rc = command_status_response_json (msg_id,-ERRREAD,cmd_reply);
							goto end;
						}
						rc = command_response_json (msg_id,val_read[0],cmd_reply);
						goto end;
					}
				}
				else{
					if(strcmp(cmd[3],"FPDCPU") == 0){
						rc = xlnx_ams_set_limits(8,"rising","temp",atof(cmd[4]));
						if(rc){
							rc = command_status_response_json (msg_id,-ERRSET,cmd_reply);
							goto end;
						}
						rc = command_status_response_json (msg_id,99,cmd_reply);
						goto end;
					}
					else if(strcmp(cmd[3],"LPDCPU") == 0){
						rc = xlnx_ams_set_limits(7,"rising","temp",atof(cmd[4]));
						if(rc){
							rc = command_status_response_json (msg_id,-ERRSET,cmd_reply);
							goto end;
						}
						rc = command_status_response_json (msg_id,99,cmd_reply);
						goto end;
					}
					else if(strcmp(cmd[3],"FPGA") == 0){
						rc = xlnx_ams_set_limits(20,"rising","temp",atof(cmd[4]));
						if(rc){
							rc = command_status_response_json (msg_id,-ERRSET,cmd_reply);
							goto end;
						}
						rc = command_status_response_json (msg_id,99,cmd_reply);
						goto end;
					}
					else{
						rc = mcp9844_set_limits(data,0,atof(cmd[4]));
						if(rc){
							rc = command_status_response_json (msg_id,-ERRSET,cmd_reply);
							goto end;
						}
						rc = command_status_response_json (msg_id,99,cmd_reply);
						goto end;
					}
				}
			}
		}
	rc = command_status_response_json (msg_id,-EINCMD,cmd_reply);
end:
	regfree(&r1);
	return rc;
}

/**
 * Parses a JSON configuration file and applies the configuration settings to the corresponding boards.
 *
 * This function takes a JSON configuration string and parses it to extract configuration parameters
 * for different boards. It iterates through the predefined config_variables array and applies the
 * corresponding settings to each board by calling the appropriate commands. If there is a configuration
 * field missing, it is skipped, as there can be partial configurations.
 *
 * @param config_json A string representing the JSON configuration to be parsed and applied.
 *
 * @return true on success, false if the JSON is invalid,
 *         or an error code if any configuration command fails.
 */
bool config_parse(const char *config_json){
	size_t N = sizeof(config_variables) / sizeof(config_variables[0]);
	json_object *jobj = json_tokener_parse(config_json);
	if (jobj == NULL) {
		DEBUG_PRINTF_1("Error parsing JSON config file\n");
		return false;
	}
	// Loop that covers the config_variables struct
	for(int i = 0; i < N; i++){
		struct config_element config_var = config_variables[i];
		json_object *jboard = NULL;
		if (!json_object_object_get_ex(jobj, config_var.board, &jboard)){
			LOG_PRINTF("The board %s is not present in the configuration file\n",config_var.board);
			continue;
		}
		json_object *jmag = NULL;
		char channel_array_name[12];
		char channel_extra[12];
		const char *mag_value;
		char cmd[64];
		char *response;
		if(config_var.env_chan == CHAN_PARAM){ //Channel parameter
			if(!strcmp(config_var.board,"DPB")){
				strcpy(channel_array_name,"SFPs");
				strcpy(channel_extra,"SFP");
			}
			else{
				strcpy(channel_array_name,"channels");
				strcpy(channel_extra,"");
			}
			json_object *jarray_chan = NULL;
			json_object *jchan = NULL;
			// Get the channels array and look for the correct parameter
			if(!json_object_object_get_ex(jboard,channel_array_name,&jarray_chan)) {
				LOG_PRINTF("The channel array %s is not present in the board %s in the configuration file\n",channel_array_name,config_var.board);
				continue;
			}
			for(int j = 0; j < config_var.chan_n; j++){
				jchan = json_object_array_get_idx(jarray_chan, j);
				if(jchan == NULL) {
					LOG_PRINTF("The channel %d is not present in the board %s in the configuration file\n",j,config_var.board);
					continue;
				}
				if(!json_object_object_get_ex(jchan,config_var.json_word,&jmag)) {
					LOG_PRINTF("The word %s is not present in the board %s in the configuration file\n",config_var.json_word,config_var.board);
					continue;
				}
				mag_value = json_object_get_string(jmag);
				if(mag_value == NULL) {
					LOG_PRINTF("The value of %s in the board %s is not present in the configuration file\n",config_var.json_word,config_var.board);
					continue;
				}
				//Concatenate the channel number up to the range specified in the struct
				sprintf(cmd,"%s_%s%d_%s",config_var.magnitude,channel_extra,j,mag_value);
				response = command_parse(cmd);
				LOG_PRINTF("Setting %s in the board %s with response %s\n",cmd,config_var.board,response);
			}
		}
		else{ //Environmental variable
			if(!json_object_object_get_ex(jboard,config_var.json_word,&jmag)) {
				LOG_PRINTF("The word %s is not present in the board %s in the configuration file\n",config_var.json_word,config_var.board);
				continue;
			}
			mag_value = json_object_get_string(jmag);
			if(mag_value == NULL) {
				LOG_PRINTF("The value of %s in the board %s is not present in the configuration file\n",config_var.json_word,config_var.board);
				continue;
			}
			sprintf(cmd,"%s_%s",config_var.magnitude,mag_value);
			response = command_parse(cmd);
			LOG_PRINTF("Setting %s in the board %s with response %s\n",cmd,config_var.board,response);
		}
	}
	json_object_put(jobj); // Free the JSON object
	return true;
}

/**
 * Parses a JSON configuration file and applies the configuration settings to the corresponding boards
 * in the order specified in the JSON file.
 *
 * This function takes a JSON configuration string and parses it to extract configuration parameters
 * for different boards. It iterates through the predefined config_variables array to find the correct command
 * and applies it to the corresponding board. The whole or just a subset of the parameters can be sent in the JSON
 *
 * @param config_json A string representing the JSON configuration to be parsed and applied.
 *
 * @return true on success, false if the JSON is invalid,
 *         or an error code if any configuration command fails.
 */

bool config_parse_ordered(const char *config_json){
	LOG_PRINTF("Parsing configuration file in the order specified in the JSON\n");
	json_object *jobj_config_root = json_tokener_parse(config_json);
	if (jobj_config_root == NULL) {
		LOG_PRINTF("Error parsing JSON config file\n");
		return false;
	}

	struct json_object_iterator it_root;
	struct json_object_iterator itEnd_root;
	const char* board_name;
	const char* mag_name;
	json_object *jobj_interval;
	int interval_ms;
	if(!json_object_object_get_ex(jobj_config_root,"interval_ms",&jobj_interval)){
		LOG_PRINTF("The interval_ms field is not present in the configuration file. Using 100ms as a default\n");
		interval_ms = 100;
	}
	else{
		interval_ms = json_object_get_int(jobj_interval);
	}

	it_root = json_object_iter_begin(jobj_config_root);
	itEnd_root = json_object_iter_end(jobj_config_root);
	while (!json_object_iter_equal(&it_root, &itEnd_root)) {

		json_object *jboard = json_object_iter_peek_value(&it_root);
		if(!json_object_is_type(jboard,json_type_object)){
			json_object_iter_next(&it_root);
			continue;
		}
		board_name = json_object_iter_peek_name(&it_root);
		struct json_object_iterator it_board;
		struct json_object_iterator itEnd_board;
		it_board = json_object_iter_begin(jboard);
		itEnd_board = json_object_iter_end(jboard);
		while (!json_object_iter_equal(&it_board, &itEnd_board)) {
			json_object *jmag = json_object_iter_peek_value(&it_board);
			mag_name = json_object_iter_peek_name(&it_board);
			
			// Check if it is a channel variable
			if((!strcmp(board_name,"DPB") && !strcmp(mag_name,"SFPs")) || (!strcmp(mag_name,"channels"))){
				char chan_name[16];
				size_t chan_N = json_object_array_length(jmag);
				for(size_t i = 0; i < chan_N; i++){
					json_object *jchan_elem = json_object_array_get_idx(jmag, i);
					struct json_object_iterator it_chan;
					struct json_object_iterator itEnd_chan;
					it_chan = json_object_iter_begin(jchan_elem);
					itEnd_chan = json_object_iter_end(jchan_elem);

					while(!json_object_iter_equal(&it_chan, &itEnd_chan)) {
						json_object *j_chan_mag = json_object_iter_peek_value(&it_chan);
						const char* mag_value_str = json_object_get_string(j_chan_mag);
						const char* mag_name_chan = json_object_iter_peek_name(&it_chan);
						char cmd[64];
						config_search_for_cmd(mag_name_chan,board_name,i,mag_value_str,cmd);
						if(strlen(cmd) == 0){
							LOG_PRINTF("No matching configuration variable found for the magnitude %s in the board %s. Skipping this configuration.\n",mag_name_chan,board_name);
							json_object_iter_next(&it_chan);
							continue;
						}
						char* response = command_parse(cmd);
						LOG_PRINTF("Setting %s in the board %s with response %s\n",cmd,board_name,response);
						usleep(interval_ms * 1000); //Sleep the configured interval between commands
						json_object_iter_next(&it_chan);
					}
				}
			}
			else{
				const char* mag_value_str = json_object_get_string(jmag);
				char cmd[64];
				config_search_for_cmd(mag_name,board_name,0,mag_value_str,cmd);
				if(strlen(cmd) == 0){
					LOG_PRINTF("No matching configuration variable found for the magnitude %s in the board %s. Skipping this configuration.\n",mag_name,board_name);
					json_object_iter_next(&it_board);
					continue;
				}
				char* response = command_parse(cmd);
				LOG_PRINTF("Setting %s in the board %s with response %s\n",cmd,board_name,response);
				usleep(interval_ms * 1000); //Sleep the configured interval between commands
			}
			json_object_iter_next(&it_board);
		}
		json_object_iter_next(&it_root);
	}

	json_object_put(jobj_config_root);
	return true;
}

/**
 * Generates the command that corresponds to the mag_name, board_name, channel and value to be configured.
 * 
 * @param mag_name Name of the magnitude to be configured, e.g. "VOLT", "CURR", "TEMP", "RMON", etc
 * @param board_name Name of the board to be configured, e.g. "DPB
 * @param chan_idx Channel index to be configured, only used for channel parameters, e.g. 0, 1, 2, etc
 * @param mag_value_str Value to be configured in string format, e.g. "ON", "OFF", "1.2", "1000", etc
 * @param cmd Output parameter where the generated command will be stored. It must be allocated by the caller with enough space to store the command.
 * 
 * @return 0 if the command is generated correctly, -EINVAL if no matching configuration variable is found for the given parameters
 */
int config_search_for_cmd(const char* mag_name, const char* board_name, int chan_idx, const char* mag_value_str, char* cmd){
	size_t N = sizeof(config_variables) / sizeof(config_variables[0]);
	for(int i = 0; i < N; i++){
		struct config_element config_var = config_variables[i];
		if(!strcmp(config_var.board,board_name) && !strcmp(config_var.json_word,mag_name)){
			char channel_extra[12];
			if(config_var.env_chan == CHAN_PARAM){
				if(!strcmp(config_var.board,"DPB")){
					strcpy(channel_extra,"SFP");
				}
				else{
					strcpy(channel_extra,"");
				}
				sprintf(cmd,"%s_%s%d_%s",config_var.magnitude,channel_extra,chan_idx,mag_value_str);
			}
			else{
				sprintf(cmd,"%s_%s",config_var.magnitude,mag_value_str);
			}
			return 0;
		}
	}
	strcpy(cmd,"");
	return -EINVAL;
}

/**
 * Retrieves the configuration data from the appropriate source and stores it in the global config_to_apply variable.
 *
 * This function obtains configuration data either from the DAQ interface (in DAQ_MODE) or from 
 * a ZMQ configuration socket (in standalone mode). The retrieved configuration is stored in the
 * global config_to_apply buffer for later use.
 *
 * @return true on success, false if there's an error receiving configuration data from the socket.
 */
bool config_get(){

	char config_json[MAX_CONFIG_SIZE];
	// Get the configuration file from config socket
	int size = 0;
	size = zmq_recv(config_router, config_json, MAX_CONFIG_SIZE, 0);
	if(size < 0){
		DEBUG_PRINTF_1("Error receiving configuration file from config socket\n");
		return false;
	}
	strcpy(config_to_apply,config_json);
	return true;
}

#ifdef DAQ_MODE
	bool config_export(std::string &config_json){
		std::string config_json_str;
		config_json_str = DAQ_Inter->GetLocalConfig();
		config_json = config_json_str;
		return true;
	}
#endif
/**
 * Takes a COPacket-formatted command and sends it to the indicated digitizer in dig_num
 * through its specific serial port. This function must allocate in the future a way to use
 * the data link to receive slow control data instead of the serial port
 *
 * @param dig_num digitizer number where the command will be sent to. 0 (DIGITIZER_0) or 1 (DIGITIZER_1), corresponding to ttyUL1 and ttyUL2 respectively
 * @param cmd valid digitizer formatted command
 * @param result result of the command
 *
 * @return 0 if correct, -ETIMEDOUT if no answer is received after several retries
 */

int dig_command_handling(int dig_num, char *cmd, char *result){

	char    pkt_char = ' ';
    uint16_t index = 0;
	int serial_port_fd;
	uint16_t *alarm_flag;
	int n;
	#ifdef USE_TIMERS
	struct timespec start_monotonic, stop_monotonic;
	struct timespec start_thread_time, stop_thread_time;
	#endif
	char read_buf[128];
	char error[128];
	char board_dev[32];
	char board_name[8];
	sem_t *sem_temp;
	strcpy(read_buf,"");
	CCOPacket pkt(COPKT_DEFAULT_START, COPKT_DEFAULT_STOP, COPKT_DEFAULT_SEP);

	switch (dig_num) {
		case DIGITIZER_0:
		strcpy(board_dev,"/dev/ttyUL1");
		strcpy(board_name,"DIG0");
		sem_temp = &sem_dig0;
		alarm_flag = &UL1_flag;
		break;
		case DIGITIZER_1:
		strcpy(board_dev,"/dev/ttyUL2");
		strcpy(board_name,"DIG1");
		sem_temp = &sem_dig1;
		alarm_flag = &UL2_flag;
		break;
		default:
		DEBUG_PRINTF_1("Invalid digitizer number \n");
		return -EINVAL;
	}
	sem_wait(sem_temp);
	//Open one device
	#ifdef USE_TIMERS
	clock_gettime(CLOCK_MONOTONIC, &start_monotonic);
	clock_gettime(CLOCK_THREAD_CPUTIME_ID, &start_thread_time);
	#endif
	serial_port_fd = open(board_dev,O_RDWR);
	if (serial_port_fd < 0) {
		//Send alarm
		DEBUG_PRINTF_1("Error opening Dig%d UART\n",dig_num);
		sem_post(sem_temp);
		status_alarm_json("DIG0","UART Lite 3", 99,0,"warning", "OFF");
		strcpy(result,"ERROR");
		return -EACCES;
	}

	// Wait until acquiring non-blocking BSD exclusive lock
	while(flock(serial_port_fd, LOCK_EX | LOCK_NB) == -1) {
		usleep(5000);
	}
	// Flush serial port before reading
	tcflush(serial_port_fd,TCIOFLUSH);

	setup_serial_port(serial_port_fd);
	write(serial_port_fd, cmd, strlen(cmd));

	for(int i = 0 ; i < SERIAL_PORT_RETRIES ;){
		// Keep reading until timeout (VTIME)
		char pkt_char = ' ';
		n = read(serial_port_fd, &pkt_char, 1);
		if(n > 0){
			if(pkt_char == pkt.GetStartChar()){
				//reset
				index = 0;
			}
			read_buf[index++] = pkt_char;
		}
		else{
			//Send Warning
			DEBUG_PRINTF_1("Warning, character not received\n");
			if(!alarm_flag[0]){
				status_alarm_json(board_name,"Serial Port", 99,0,"warning", "OFF");
			}
			count_fails_until_success++;
			count_since_reset++;
			i++;
		}
		if(pkt_char == pkt.GetStopChar()){
			//read() doesn't add null terminated character at the end because it reads binary data
			read_buf[index] = '\0';
			count_fails_until_success = 0;
			strcpy(result,read_buf);
			goto success;
		}
	}
	//Send Critical error
	close(serial_port_fd);
	DEBUG_PRINTF_1("Critical, character not received\n");
	if(!alarm_flag[0]){
		alarm_flag[0] = 1;
		status_alarm_json(board_name,"Serial Port", 99,0,"critical","OFF");
	}
	strcpy(result,"ERROR IN Digitizer Reading");
	DEBUG_PRINTF_2("Digitizer Timedout in command %s\n",cmd);
	// Release the two locking mechanisms
	flock(serial_port_fd, LOCK_UN);
	sem_post(sem_temp);
	return -ETIMEDOUT;
success:
	close(serial_port_fd);
	DEBUG_PRINTF_2("Digitizer successful in command %s with response %s\n",cmd,result);
	// Release the two locking mechanisms
	alarm_flag[0] = 0;  // Set back the alarm_flag to send any alarm in case of an error
	flock(serial_port_fd, LOCK_UN);
	sem_post(sem_temp);
	#ifdef USE_TIMERS
	clock_gettime(CLOCK_MONOTONIC, &stop_monotonic);
	clock_gettime(CLOCK_THREAD_CPUTIME_ID, &stop_thread_time);
	LOG_PRINTF("Time taken for Dig command %s: %f ms\n", cmd, (stop_monotonic.tv_sec - start_monotonic.tv_sec)*1e3 + (stop_monotonic.tv_nsec - start_monotonic.tv_nsec) / 1e6);
	LOG_PRINTF("Thread CPU time taken for Dig command %s: %f ms\n", cmd, (stop_thread_time.tv_sec - start_thread_time.tv_sec)*1e3 + (stop_thread_time.tv_nsec - start_thread_time.tv_nsec) / 1e6);
	#endif
	return 0;
}

/**
 * Transforms DPB style command to a COPacket formatted command for digitizer.
 *
 * @param digcmd digitizer command given as a result of this function
 * @param cmd valid DPB formatted command split into words
 * @param words_n number of words of the DPB formatted command
 *
 * @return 0 if correct, -ETIMEDOUT if no answer is received after several retries
 */
int dig_command_translation(char *digcmd, char **cmd, int words_n){
	int rc = 0;
	
	int dig_cmd_id = 0;
	int value1 = 0;
	int value2 = 0;
	CCOPacket pkt(COPKT_DEFAULT_START, COPKT_DEFAULT_STOP, COPKT_DEFAULT_SEP);
	rc = get_dig_hash_table_command(cmd,&dig_cmd_id);
	DEBUG_PRINTF_2("Retrieved command from dig hash table: %d \n",dig_cmd_id);
	if(rc){
		pkt.CreatePacket(digcmd, HkDigCmdList.CmdList[HKDIG_ERRO].CmdString);
		return -EINVAL;
	}

	//Build COPacket
	switch (dig_cmd_id){

		// Case 3 words
		// Reset the TDC counters of all channels at once
		case HKDIG_TDC_RST:
		// Reset Aurora link, both primary and secondary
		case HKDIG_RST_AURORA_LINK:
		case HKDIG_GET_GW_VER:

		case HKDIG_GET_GW_DATE:

		// Calibration board commands
		case HKDIG_GET_CAL_PLS_AMP:

		// Disable all FE clearing bit in Board control register
		case HKDIG_STOP_FE_ALL:
		// Enable all FE setting bit in Board control register
		case HKDIG_START_FE_ALL:
		// Enable all FEs and all DAQ setting bits in board control register
		case HKDIG_START_DAQ_ALL:
		// Disable all FEs and all DAQ clearing bits in board control register
		case HKDIG_STOP_DAQ_ALL:

		// Run Rate monitor
		case HKDIG_RUN_RMON:
		// Get Software date and time of compilation. Use menu_str to store data
		case HKDIG_GET_HW_VER:

		case HKDIG_GET_SW_VER:

		case HKDIG_GET_BOARD_STATUS:

		case HKDIG_GET_BOARD_CNTRL:

		case HKDIG_GET_TB_REG:

		case HKDIG_GET_TB_ST:

		// Get TLink lock status
		case HKDIG_GET_TLNK_LOCK:

		// EEPROM commands
		case HKDIG_GET_EEPROM_OUI:			// Returns EEPROM OUI code
		case HKDIG_GET_EEPROM_EID:	

		// Get Rate monitor interval
		case HKDIG_GET_RMON_PER:


		// Get uptime in seconds
		case HKDIG_GET_UPTIME:

		// Get clock selection
		case HKDIG_GET_CLOCK:

		// 3.3VA is divided by 2 (1.65V): multiply value in mV by 2
		case HKDIG_GET_BOARD_3V3A:

		// 12VA is divided by 7.8 (1.54V): multiply value in mV by 78/10
		case HKDIG_GET_BOARD_12VA:

		// I=V/2
		case HKDIG_GET_BOARD_I12V:

		// 5VA is divided by 3.85 (1.54V): multiply value in mV by 385/100
		case HKDIG_GET_BOARD_5V0A:

		// 5VF is divided by 3.85 (1.54V): multiply value in mV by 385/100
		case HKDIG_GET_BOARD_5V0F:

		// C12V is divided by 7.8 (1.54V): multiply value in mV by 78/10
		case HKDIG_GET_BOARD_C12V:

		// I of 5VF is calculated dividing read voltage by 3.6: multiply value in mV by 10/36
		case HKDIG_GET_BOARD_I5VA:

		// I of 3.3VA is calculated dividing read voltage by 3.6: multiply value in mV by 10/36
		case HKDIG_GET_BOARD_I3V3A:

		// I of 12VA is calculated dividing read voltage by 7.8: multiply value in mV by 10/78
		case HKDIG_GET_BOARD_I12VA:

		// Read Temperature from LTM84 sensors
		case HKDIG_GET_BOARD_TFE:

		case HKDIG_GET_BOARD_TFPGA:

		case HKDIG_GET_BOARD_TPWR:

		// Get all sensors data from BME280
		case HKDIG_GET_BME_DATA:

		// Get Temperature calibration data
		case HKDIG_GET_BME_TCAL:

		// Get Pressure
		case HKDIG_GET_BME_HCAL:

		// Get pressure calibration data
		case HKDIG_GET_BME_PCAL:

		case HKDIG_GET_RMON_MUX_N:			// Get board MUX rate monitor for channel N

		//Get Pedestal Stagger
		case HKDIG_GET_RMON_RST_N:

		// Get Pedestal period
		case HKDIG_GET_PED_PERIOD:

		//Get Pedestal Stagger
		case HKDIG_GET_PED_STAGGER:

		// OD Commands
		case HKDIG_GET_OD_SEL_REG:

		//Get Board TCHs
		case HKDIG_GET_BOARD_TCH0:
		case HKDIG_GET_BOARD_TCH11:
		case HKDIG_GET_BOARD_TCH0R:
		case HKDIG_GET_BOARD_TCH11R:
		case HKDIG_GET_BOARD_5VOD:
		case HKDIG_GET_BOARD_I5VOD:
		case HKDIG_GET_5V0A_EEPROM:

		
			pkt.CreatePacket(digcmd, HkDigCmdList.CmdList[dig_cmd_id].CmdString);
			break;


		// Case 4 words
		case HKDIG_GET_THR_NUM:
		case HKDIG_GET_IT_NUM:
		case HKDIG_GET_DT_NUM:
		case HKDIG_GET_PED_ENABLE:
		
		// Enable FE for channel n
		case HKDIG_START_FE_N:
		// Disable FE for channel n
		case HKDIG_STOP_FE_N:
		// Start DAQ for channel n
		case HKDIG_START_DAQ_N:

		// Stop DAQ acquisition, leaving pedestal and calibration unchanged
		case HKDIG_STOP_DAQ_N:

		case HKDIG_GET_CHN_STATUS:

		case HKDIG_GET_CHN_CNTRL:

		// Calibration board commands
		case HKDIG_SET_CAL_POWER:
		case HKDIG_SET_CAL_PLS_LEN:
		case HKDIG_SET_CAL_PLS_AMP:
		case HKDIG_SET_CAL_NPDN:
		case HKDIG_SET_CAL_MUTE:
		case HKDIG_SET_CAL_PLSEN:

		// Set RMon interval
		case HKDIG_SET_RMON_PER:

		case HKDIG_GET_OD_SEL_N:

		// Return the rmon for this channel
		case HKDIG_GET_RMON_ADC_N:			// Get ADC rate monitor value for channel N
		case HKDIG_GET_RMON_TDC_N:			// Get TDC rate monitor value for channel N
		case HKDIG_GET_RMON_FMT_N:			// Get FMT rate monitor value for channel N
		case HKDIG_GET_CHN_LG_CHG:
    	case HKDIG_GET_CHN_HG_CHG:

		//Calibration setting paarmeters
		case HKDIG_SET_CAL_PERIOD:
		case HKDIG_SET_CAL_TYPE:
		

		// Pedestal commands
		case HKDIG_SET_PED_PERIOD:
		case HKDIG_SET_PED_STAGGER:

		case HKDIG_RO_FMON_N:
		
		case HKDIG_SET_5V0A:
		case HKDIG_SET_5V0A_EEPROM:

		case HKDIG_SET_TB_REG:

		// Set RMON enable or disable
		case HKDIG_RUN_RMON_EN:
		case HKDIG_RUN_RMON_DIS:

		// Setting OD ADC Speed
		case HKDIG_SET_ADS_PSC:

		value1 = atoi(cmd[3]);
		pkt.CreatePacket(digcmd, HkDigCmdList.CmdList[dig_cmd_id].CmdString, (uint32_t)value1);
		break;


		case HKDIG_SET_THR_ALL:
		case HKDIG_SET_IT_ALL:
		case HKDIG_SET_DT_ALL:

		value1 = atoi(cmd[4]);
		pkt.CreatePacket(digcmd, HkDigCmdList.CmdList[dig_cmd_id].CmdString, (uint32_t)value1);
		break;
		
		case HKDIG_SET_AUR_DEMUX:
		if(!strcmp(cmd[3],"ON"))
			value1 = 1;
		else {
			value1 = 0;
		}
		pkt.CreatePacket(digcmd, HkDigCmdList.CmdList[dig_cmd_id].CmdString, (uint32_t)value1);
		break;
		// Set calibrator gain to HIGH (1) or LOW (0)
		case HKDIG_SET_CAL_GAIN:
		if(!strcmp(cmd[3],"HIGH"))
			value1 = 1;
		else {
			value1 = 0;
		}
		pkt.CreatePacket(digcmd, HkDigCmdList.CmdList[dig_cmd_id].CmdString, (uint32_t)value1);
		break;

		//// Case 5 words
		case HKDIG_SET_THR_NUM:
		case HKDIG_SET_IT_NUM:
		case HKDIG_SET_DT_NUM:

		// Setting pedestal type per channel
		case HKDIG_SET_PED_ENABLE:

		// Setting Channel control
		case HKDIG_SET_CHN_CNTRL:

		// Sum of charges for channel n
		case HKDIG_GET_CHN_LG_SUM:
		case HKDIG_GET_CHN_HG_SUM:

		value1 = atoi(cmd[3]);
		value2 = atoi(cmd[4]);
		pkt.CreatePacket(digcmd, HkDigCmdList.CmdList[dig_cmd_id].CmdString, (uint32_t)value1, (uint32_t)value2);
		break;

		// OD Commands. Special case of SET ODSELN and ODSEL. The first one needs 2 parameters, the second one only 1d
		case HKDIG_SET_OD_SEL_REG:
		if(!strcmp(cmd[2],"ODSELN")){
			value1 = atoi(cmd[3]);
			value2 = atoi(cmd[4]);
			pkt.CreatePacket(digcmd, HkDigCmdList.CmdList[dig_cmd_id].CmdString, (uint32_t)value1, (uint32_t)value2);
		}
		else {
			value1 = atoi(cmd[3]);
			pkt.CreatePacket(digcmd, HkDigCmdList.CmdList[dig_cmd_id].CmdString, (uint32_t)value1);
		}
		break;

		// Select clock
		case HKDIG_SET_CLOCK:
		if(!strcmp(cmd[3],"DPB"))
			value1 = 1;
		else {
			value1 = 0;
		}
		pkt.CreatePacket(digcmd, HkDigCmdList.CmdList[dig_cmd_id].CmdString, (uint32_t)value1);
		break;

		// ON OFF settings
		case HKDIG_SET_CAL_N:
		value1 = atoi(cmd[3]);
		if(!strcmp(cmd[4],"ON"))
			value2 = 1;
		else {
			value2 = 0;
		}
		pkt.CreatePacket(digcmd, HkDigCmdList.CmdList[dig_cmd_id].CmdString, (uint32_t)value1, (uint32_t)value2);
		break;


		case HKDIG_ERRO:
			pkt.CreatePacket(digcmd, HkDigCmdList.CmdList[dig_cmd_id].CmdString);
			return -EINVAL;
			break;
		default:
			pkt.CreatePacket(digcmd, HkDigCmdList.CmdList[HKDIG_ERRO].CmdString);
			return -EINVAL;
			break;
 
	}
	// Convert back into string
	return rc;
}


/**
 * Takes a COPacket formatted response strips the answer from it and packages it
 * into a Command response type JSON
 *
 * @param board_response digitizer formatted response string
 * @param reply pointer to where the JSON will be stored
 * @param msg_id integer with a message id sent by the DAQ. Must be included in the response
 * @param cmd DPB formatted command for additional parsing
 *
 * @return always returns 0. the error is encapsulated into the JSON string to be sent to the DAQ
 */
int dig_command_response(char *board_response,char *reply,int msg_id, char **cmd){

	COPacketResponse_type	pktError=COPACKET_NOERR;
	CCOPacket pkt(COPKT_DEFAULT_START, COPKT_DEFAULT_STOP, COPKT_DEFAULT_SEP);
	CCOPacket pkt_bme(COPKT_DEFAULT_START, COPKT_DEFAULT_STOP, COPKT_DEFAULT_SEP);
	
	pktError = pkt.LoadString(board_response);

	char daq_response[64];
	char digcmd[32];
	char bme_data[64];
	char *bme_value;
	char *value,*temp;
	char calT[64],calH[64],calP[64];
	float float_value;
	int  dig_num;
	int32_t tf;
	if(!strcmp(cmd[1],"DIG0")){
		dig_num = DIGITIZER_0;
		strcpy(calT,dig0_calT);
		strcpy(calH,dig0_calH);
		strcpy(calP,dig0_calP);
	}
	else{
		dig_num = DIGITIZER_1;
		strcpy(calT,dig1_calT);
		strcpy(calH,dig1_calH);
		strcpy(calP,dig1_calP);
	}
	// Get Command field of the received response
	int16_t cmdIdx = pkt.GetNextFiedlAsCOMMAND(HkDigCmdList);
	if(!strcmp(cmd[0],"READ")){
		if(cmdIdx == HKDIG_ERRO){
			command_status_response_json(msg_id,-ERRREAD,reply);
			DEBUG_PRINTF_1("Error in digitizer %d response for READ command %s\n",dig_num,board_response);
			return 0;
		}
		while(temp = pkt.GetNextField()) {
			value = temp;
		}
		switch (cmdIdx){
			//Float
					case HKDIG_GET_BOARD_3V3A:
					case HKDIG_GET_BOARD_12VA:
					case HKDIG_GET_BOARD_I12V:
					case HKDIG_GET_BOARD_5V0A:
					case HKDIG_GET_BOARD_5V0F:
					case HKDIG_GET_BOARD_C12V:
					case HKDIG_GET_BOARD_I5VA:
					case HKDIG_GET_BOARD_I3V3A:
					case HKDIG_GET_BOARD_I12VA:
						float_value = atof(value);
						float_value = float_value / 1000;  // Convert from mA to A or from mV to V
						command_response_json(msg_id,float_value,reply);
						break;
					case HKDIG_GET_BOARD_TFE:
					case HKDIG_GET_BOARD_TFPGA:
					case HKDIG_GET_BOARD_TPWR:
					case HKDIG_GET_BOARD_TCH0:
					case HKDIG_GET_BOARD_TCH11:
						float_value = atof(value);
						float_value = float_value / 100;  // Convert to degrees
						command_response_json(msg_id,float_value,reply);
						break;
					// BME280 commands. Special case
					case HKDIG_GET_BME_TCAL:
					case HKDIG_GET_BME_HCAL:
					case HKDIG_GET_BME_PCAL:
						pkt.CreatePacket(digcmd, HkDigCmdList.CmdList[HKDIG_GET_BME_DATA].CmdString);
						dig_command_handling(dig_num,digcmd,bme_data);
						pktError = pkt_bme.LoadString(bme_data);
						// Get the cmdIdx
						cmdIdx = pkt_bme.GetNextFiedlAsCOMMAND(HkDigCmdList);
						if(cmdIdx == HKDIG_GET_BME_DATA){
							bme_value = pkt_bme.GetNextField();
							bme280_get_temp(bme_value,calT,&tf,&float_value);
							if(!strcmp("TEMP",cmd[2])){
							command_response_json(msg_id,float_value,reply);
							}
							else{
								if(!strcmp("RELHUM",cmd[2])){
									bme280_get_relhum(bme_value,calH,&tf,&float_value);
									command_response_json(msg_id,float_value,reply);
								}
								else{
									bme280_get_press(bme_value,calP,&tf,&float_value);
									command_response_json(msg_id,float_value,reply);
								}
							}
						}
						else{
							command_status_response_json (msg_id,-ERRSET,reply);
						}
						break;
					default:
						command_response_string_json(msg_id,value, reply);
						break;
		}
	}
	else{ // If it is SET, we just return OK in case digitizer doesnt reply with an error
		if(cmdIdx != HKDIG_ERRO){
			char response_str[32];
			strcpy(response_str,"OK");
			command_response_string_json(msg_id,response_str,reply);
		}
		else{
			command_status_response_json(msg_id,-ERRSET,reply);
			DEBUG_PRINTF_1("Error in digitizer %d response for SET command %s\n",dig_num,board_response);
		}
	}

	return 0;
}

/**
 * Takes a CAEN formatted command for HV/LV and sends it through serial ports
 * Then it awaits for an answer, with a given timeout.
 *
 * @param board_dev file location of the serial port connected to HV/LV
 * @param cmd valid CAEN formatted command
 * @param result result of the command
 *
 * @return 0 if correct, -ETIMEDOUT if no answer is received after several retries
 */
int hv_lv_command_handling(char *board_dev, char *cmd, char *result){
	int serial_port_UL3;
	int n;
	#ifdef USE_TIMERS
	struct timespec start_monotonic, stop_monotonic;
	struct timespec start_thread_time, stop_thread_time;
	#endif
	uint16_t *alarm_flag;
	char read_buf[128];
	char error[128];
	strcpy(read_buf,"");
	sem_wait(&sem_hvlv);

	if(!strcmp(board_dev,"/dev/ttyUL3")){
		alarm_flag = &UL3_flag;
	}
	else if(!strcmp(board_dev,"/dev/ttyUL4")){
		alarm_flag = &UL4_flag;
	}
	else{
		DEBUG_PRINTF_1("Invalid HV/LV UART \n");
		return -EINVAL;
	}
	//Open one device
	errno = 0;
	#ifdef USE_TIMERS
	clock_gettime(CLOCK_MONOTONIC, &start_monotonic);
	clock_gettime(CLOCK_THREAD_CPUTIME_ID, &start_thread_time);
	#endif
	serial_port_UL3 = open(board_dev,O_RDWR);
	if (serial_port_UL3 < 0) {
		//Send alarm
		char error_buffer[64];
		strerror_r(errno,error_buffer,sizeof(error_buffer));
		DEBUG_PRINTF_1("Error opening HV/LV UART %s\n",error_buffer);
		sem_post(&sem_hvlv);
		status_alarm_json("HV/LV","UART Lite 3", 99,0,"warning","OFF");
		strcpy(result,"ERROR");
		return -EACCES;
	}
	// Wait until acquiring non-blocking BSD exclusive lock
	while(flock(serial_port_UL3, LOCK_EX | LOCK_NB) == -1) {
		usleep(5000);
	}
	tcflush(serial_port_UL3,TCIOFLUSH);

	setup_serial_port(serial_port_UL3);
	write(serial_port_UL3, cmd, strlen(cmd));
	tcdrain(serial_port_UL3);
	// Try with UL3
	for(int i = 0 ; i < SERIAL_PORT_RETRIES ;){
		// Keep reading until timeout (VTIME)
		char temp_buf[8];
		n = read(serial_port_UL3, temp_buf, sizeof(temp_buf));
		if(n > 0){
			//read() doesn't add null terminated character at the end because it reads binary data
			temp_buf[n] = '\0';
			strcat(read_buf,temp_buf);
		}
		else{
			//Send Warning
			DEBUG_PRINTF_1("Warning, character not received\n");
			if(!alarm_flag[0]){
				status_alarm_json("HV/LV","UART Lite 3", 99,0,"warning","OFF");
			}
			count_fails_until_success++;
			count_since_reset++;
			i++;
		}
		if(temp_buf[n-1] == '\n'){
			count_fails_until_success = 0;
			strcpy(result,read_buf);
			goto success;
		}
	}
	//Send Critical error
	close(serial_port_UL3);
	DEBUG_PRINTF_1("Critical, character not received\n");
	if(!alarm_flag[0]){
		status_alarm_json("HV/LV","UART Lite 3", 99,0,"critical","OFF");
		alarm_flag[0] = 1;
	}
	strcpy(result,"ERROR IN HV/LV Reading");
	DEBUG_PRINTF_2("HV/LV Timedout in command %s\n",cmd);
	usleep(hv_lv_sleep_delay);
	// Release the two locking mechanisms
	flock(serial_port_UL3, LOCK_UN);
	sem_post(&sem_hvlv);
	return -ETIMEDOUT;
success:
	close(serial_port_UL3);
	usleep(hv_lv_sleep_delay);
	alarm_flag[0] = 0;
	cmd[strlen(cmd)-1] = '0';
	cmd[strlen(cmd)-2] = '0';
	DEBUG_PRINTF_2("HV/LV Successful in command %s with response %s\n",cmd,result);
	// Release the two locking mechanisms
	flock(serial_port_UL3, LOCK_UN);
	sem_post(&sem_hvlv);
	#ifdef USE_TIMERS
	clock_gettime(CLOCK_MONOTONIC, &stop_monotonic);
	clock_gettime(CLOCK_THREAD_CPUTIME_ID, &stop_thread_time);
	LOG_PRINTF("Time taken for HV/LV command %s: %f ms\n", cmd, (stop_monotonic.tv_sec - start_monotonic.tv_sec)*1e3 + (stop_monotonic.tv_nsec - start_monotonic.tv_nsec) / 1e6);
	LOG_PRINTF("Thread CPU time taken for HV/LV command %s: %f ms\n", cmd, (stop_thread_time.tv_sec - start_thread_time.tv_sec)*1e3 + (stop_thread_time.tv_nsec - start_thread_time.tv_nsec) / 1e6);
	#endif
	return 0;
}

/**
 * Transforms DPB style command to a CAEN formatted command for HV/LV.
 *
 * @param hvlvcmd Beginning of the command string for CAEN command, to distinguish between HV/LV
 * Should be "$BD:0/1,$CMD:"
 * @param cmd valid DPB formatted command split into words
 * @param words_n number of words of the DPB formatted command
 *
 * @return 0 if correct, -ETIMEDOUT if no answer is received after several retries
 */
int hv_lv_command_translation(char *hvlvcmd, char **cmd, int words_n){
	int rc = 0;
	char chancode[8] = "CH:";
	if(!strcmp(cmd[0],"READ")){
		strcat(hvlvcmd,"MON,");
	}
	else{
		strcat(hvlvcmd,"SET,");
	}
	if(words_n >=4){
		strcat(chancode,cmd[3]);
		strcat(hvlvcmd,chancode);
		strcat(hvlvcmd,",");
	}
	strcat(hvlvcmd,"PAR:");
	char opcode[8];
	if(!strcmp(cmd[1],"LV")){
		if(!strcmp(cmd[2],"STATUS") && (!strcmp(cmd[3],"0") || !strcmp(cmd[3],"1"))){
			strcpy(opcode, "BCEN");
		}
		else{
			rc = get_lv_hash_table_command(cmd[2],opcode);
			if(rc){
				strcpy(hvlvcmd,"ERROR");
				return -EINVAL;
			}
		}
	}
	else{
		if(!strcmp(cmd[0],"SET") && !strcmp(cmd[2],"VOLT") ){
			strcpy(opcode, "VSET");
		}
		else if(!strcmp(cmd[0],"SET") && !strcmp(cmd[2],"CURR") ){
			strcpy(opcode, "ISET");
		}
		else if(!strcmp(cmd[0],"SET") && !strcmp(cmd[2],"STATUS") ){
			strcpy(opcode, "PW");
		}
		else {
			rc = get_hv_hash_table_command(cmd[2],opcode);
			if(rc){
				strcpy(hvlvcmd,"ERROR");
				return -EINVAL;
			}

		}
	}
	strcat(hvlvcmd,opcode);
	if(words_n==5){
		strcat(hvlvcmd,",VAL:");
		strcat(hvlvcmd,cmd[4]);
	}
	strcat(hvlvcmd,"\r\n");
	return 0;

}

/**
 * Takes a CAEN formatted response for HV/LV, strips the answer from it and packages it
 * into a Command response type JSON
 *
 * @param board_response CAEN formatted response string
 * @param reply pointer to where the JSON will be stored
 * @param msg_id integer with a message id sent by the DAQ. Must be included in the response
 * @param cmd DPB formatted command for additional parsing
 *
 * @return always returns 0. the error is encapsulated into the JSON string to be sent to the DAQ
 */
int hv_lv_command_response(char *board_response,char *reply,int msg_id, char **cmd){
	// Strip the returned value from response string
	char mag_str[64];
	char *target = NULL;
	char *start, *end;
	char start_string[32];
	if((!strcmp(cmd[1],"LV") && !(lv_connected || hv_lv_used)) || (!strcmp(cmd[1],"HV") && !(hv_connected || hv_lv_used))){
		command_response_string_json(msg_id,board_response,reply);
		return 0;
	}
	if(!strcmp(cmd[0],"READ")){
		strcpy(start_string,"#CMD:OK,VAL:");
	}
	else{
		strcpy(start_string,"#CMD:OK");
	}

	if ( (start = strstr( board_response, start_string )) ){
		start += strlen( start_string );
		if ( (end = strstr( start, "\r\n" )) )
		{
			target = ( char * )malloc( end - start + 1 );
			if(target){
				memcpy( target, start, end - start );
				target[end - start] = '\0';
				strcpy(mag_str,target);
				free(target);
			}
			else {
				if(!strcmp(cmd[0],"READ")){
					strcpy(mag_str,"ERROR: READ operation not successful");
					DEBUG_PRINTF_1("Error in READ HV/LV command , got %s",board_response);
				}
				else {
					strcpy(mag_str,"ERROR: SET operation not successful");
					DEBUG_PRINTF_1("Error in SET HV/LV command , got %s",board_response);
				}
				goto end;
			}

		}
		else {
			if(!strcmp(cmd[0],"READ")){
				strcpy(mag_str,"ERROR: READ operation not successful");
				DEBUG_PRINTF_1("Error in READ HV/LV command , got %s",board_response);
			}
			else {
				strcpy(mag_str,"ERROR: SET operation not successful");
				DEBUG_PRINTF_1("Error in SET HV/LV command , got %s",board_response);
			}
			goto end;
		}
	}
	else {
		if(!strcmp(cmd[0],"READ")){
			strcpy(mag_str,"ERROR: READ operation not successful");
			DEBUG_PRINTF_1("Error in READ HV/LV command , got %s",board_response);
		}
		else {
			strcpy(mag_str,"ERROR: SET operation not successful");
			DEBUG_PRINTF_1("Error in SET HV/LV command , got %s",board_response);
		}
		goto end;
	}

	if(!strcmp(cmd[0],"SET"))
		strcpy(mag_str,"OK");
	else if(!strcmp(cmd[1],"HV") && !strcmp(cmd[2],"STATUS")){
		int mag_status = atoi(mag_str) & 0x1;
		if(mag_status){
			strcpy(mag_str,"ON");
		}
		else{
			strcpy(mag_str,"OFF");
		}
	}
	else if(!strcmp(cmd[1],"HV") && !strcmp(cmd[2],"CHANERR")){
		int mag_status = atoi(mag_str) & (0x1 << 13);
		if(mag_status){
			strcpy(mag_str,"ON");
		}
		else{
			strcpy(mag_str,"OFF");
		}
	}
end:	command_response_string_json(msg_id,mag_str,reply);
		return 0;
}

/**
 * Setups a given serial port with the standard 115200, 8 bits 1 stop bit no parity and flow control disabled
 *
 * @param serial_port file descriptor of the already opened serial port
 *
 * @return 0 if correct, -1 if failed to set the attributes
 */
int setup_serial_port(int serial_port){

	struct termios tty;
	if(tcgetattr(serial_port, &tty) != 0) {
    	DEBUG_PRINTF_2("Error %i from tcgetattr: %s\n", errno, strerror(errno));
		return -1;
	}
	tty.c_cflag &= ~PARENB; // Clear parity bit, disabling parity (most common)
	tty.c_cflag &= ~CSTOPB; // Clear stop field, only one stop bit used in communication (most common)
	tty.c_cflag &= ~CSIZE; // Clear all bits that set the data size 
	tty.c_cflag |= CS8; // 8 bits per byte (most common)
	tty.c_cflag &= ~CRTSCTS; // Disable RTS/CTS hardware flow control (most common)
	tty.c_cflag |= CREAD | CLOCAL; // Turn on READ & ignore ctrl lines (CLOCAL = 1)

	tty.c_lflag &= ~ICANON;
	tty.c_lflag &= ~ECHO; // Disable echo
	tty.c_lflag &= ~ECHOE; // Disable erasure
	tty.c_lflag &= ~ECHONL; // Disable new-line echo
	tty.c_lflag &= ~ISIG; // Disable interpretation of INTR, QUIT and SUSP
	tty.c_iflag &= ~(IXON | IXOFF | IXANY); // Turn off s/w flow ctrl
	tty.c_iflag &= ~(IGNBRK|BRKINT|PARMRK|ISTRIP|INLCR|IGNCR|ICRNL); // Disable any special handling of received bytes

	tty.c_oflag &= ~OPOST; // Prevent special interpretation of output bytes (e.g. newline chars)
	tty.c_oflag &= ~ONLCR; // Prevent conversion of newline to carriage return/line feed

	tty.c_cc[VTIME] = SERIAL_PORT_TIMEOUT; // Set VTIME to the read timeout specified in the macro
	tty.c_cc[VMIN] = 0;
	cfsetispeed(&tty, B115200);
	cfsetospeed(&tty, B115200);

	if (tcsetattr(serial_port, TCSANOW, &tty) != 0) {
    	DEBUG_PRINTF_2("Error %i from tcsetattr: %s\n", errno, strerror(errno));
		return -1;
	}

	//Set the serial port in low latency mode

	struct serial_struct serial_settings;
	ioctl(serial_port, TIOCGSERIAL, &serial_settings);
	serial_settings.flags |= ASYNC_LOW_LATENCY;
	ioctl(serial_port, TIOCSSERIAL, &serial_settings);

	return 0;
}

/**
 * Reads HV related alarms and sends the corresponding alert message if any of the alarms is detected.
 * Currently, the alarms from the HV being read are overvoltage, overcurrent, undervoltage and TRIP
 *
 * @return 0 if correct, negative number if failed to send JSON alarm
 */
int hv_read_alarms(){
	// // We just read the Status register from the HV
	char hvlvcmd[40];
	char buffer[8];
	char response[40];
	char mag_str[32];
	int rc = 0;
	int OVC_flag, OVV_flag, UNV_flag, TRIP_flag;
	//Get Timestamp
	uint64_t timestamp;
	timestamp = timestamp_ms();

	//Parse all channels
	for(int i = 0 ; i < 24; i++){
		strcpy(hvlvcmd,"$BD:1,$CMD:MON,CH:");
		sprintf(buffer, "%d",i);
		strcat(hvlvcmd,buffer);
		strcat(hvlvcmd,",PAR:STATUS\r\n");
		hv_lv_command_handling(hv_rs485_driver,hvlvcmd,response);
		char *target = NULL;
		char *start, *end;
		if ( (start = strstr( response, "#CMD:OK,VAL:" ) )){
			start += strlen( "#CMD:OK,VAL:" );
			if ( (end = strstr( start, "\r\n" )) )
			{
				target = ( char * )malloc( end - start + 1 );
				if(target){
					memcpy( target, start, end - start );
					target[end - start] = '\0';
					strcpy(mag_str,target);
				}
				else{
					strcpy(mag_str,"ERROR");
				}
				free(target);
			}
			else {
				rc = -EINVAL;
				strcpy(mag_str,"ERROR");
				return rc;
			}
		}
		else {
				rc = -EINVAL;
				strcpy(mag_str,"ERROR");
				return rc;
		}
		//Get overcurrent, overvoltage, undervoltage and trip bit flags
		OVC_flag = atoi(mag_str) & BIT(3);
		if(OVC_flag)
			rc = status_alarm_json("HV","Overcurrent",i,timestamp,"critical","ON");
		OVV_flag = atoi(mag_str) & BIT(4);
		if(OVV_flag)
			rc = status_alarm_json("HV","Overvoltage",i,timestamp,"critical","ON");
		UNV_flag = atoi(mag_str) & BIT(5);
		if(UNV_flag)
			rc = status_alarm_json("HV","Undervoltage",i,timestamp,"critical","ON");
		TRIP_flag = atoi(mag_str) & BIT(6);
		if(TRIP_flag)
			rc = status_alarm_json("HV","TRIP",i,timestamp,"critical","ON");
	}
	return rc;

}
/** @} */


/************************** Other functions ******************************/
/** @defgroup other Other Functions
 *  Miscellaneous functions
 *  @{
 */
/**
 * Generates UUID
 *
 * @param uuid String where UUID is stored
 *
 * @return 0 and stores the UUID generated
 */
int gen_uuid(char *uuid) {
    char v[] = {'0', '1', '2', '3', '4', '5', '6', '7', '8', '9', 'a', 'b', 'c', 'd', 'e', 'f'};
    //8 dash 4 dash 4 dash 12
    static char buf[33] = {0};

    //gen random for all spaces
    for(int i = 0; i < 32; ++i) {
        buf[i] = v[rand()%16];
    }

    //put dashes in place
    buf[8] = '-';
    buf[13] = '-';
    buf[18] = '-';

    //needs end byte
    buf[32] = '\0';
    strcpy(uuid,buf);

    return 0;
}

/**
 * Read from Shared memory to get IIO_EVENT_MONITOR Events
 *
 * @param channel Channel that triggered the alarm
 * @param ev_type Direction of event triggered
 * @param ch_type Type of channel that triggered the event
 *
 * @return 0
 */
int read_shm(int *channel, char *ev_type, char *ch_type){
	memoryID = shmget(MEMORY_KEY, sizeof(struct wrapper), 0);
	if (memoryID == -1) {
	      perror("Shared memory");
	      return 1;
	   }

	memory = static_cast<wrapper *>(shmat(memoryID, NULL, 0));
	channel[0] = memory->chn;
	strcpy(ev_type,memory->ev_type);
	strcpy(ch_type,memory->ch_type);
	 if (shmdt(memory) == -1) {
	      perror("shmdt");
	      return 1;
	   }
	return 0;
}
/**
 * Get Temperature measurement from BME280 (in the digitizer)
 *
 * @param data Data string from BME280
 * @param cal Calibration temperature string from BME280
 *
 * @return 0
 */
int bme280_get_temp(char *data,char *cal,int32_t *tf, float *temp){
	
	char temp_data[16];
	char substr[5];
	// Get temperature raw data and calibration from BME sampled data
	strncpy(temp_data,data+6,6);
	temp_data[6] = '\0';

	// Convert data and calibration
	int32_t data_int;
	unsigned short cal_T1;
	signed short cal_T2;
	signed short cal_T3;
	sscanf(temp_data,"%x",&data_int);
	for(int i = 0; i < 3; i++){
		// Switch endianness
		substr[2] = cal[4*i];
		substr[3] = cal[4*i + 1];
		substr[0] = cal[4*i + 2];
		substr[1] = cal[4*i + 3];
		substr[4] = '\0';
		switch(i){
			case 0:
			sscanf(substr,"%hx",&cal_T1);
			break;
			case 1:
			sscanf(substr,"%hx",&cal_T2);
			break;
			case 2:
			sscanf(substr,"%hx",&cal_T3);
			break;
		}
	}
	data_int = data_int>>4;

	// Perform the compensation calculations
	int32_t v1,v2;
	v1 = ((((data_int>>3) - ((int32_t)cal_T1<<1))) * ((int32_t)cal_T2)) >> 11;
  	v2 = (((((data_int>>4)-((int32_t)cal_T1)) * ((data_int>>4)-((int32_t)cal_T1))) >> 12) * ((int32_t)cal_T3)) >> 14;
  	tf[0] = v1+v2;
	int32_t temp_int = (tf[0]*5+128) >> 8;
  	temp[0] = (float) (temp_int*0.01);

	return 0;
}

/**
 * Get Pressure measurement from BME280 (in the digitizer)
 *
 * @param data Data string from BME280
 * @param cal Calibration pressure string from BME280
 * @param tf Temperature parameter needed for pressure calculation
 * @param press Pressure computed
 *
 * @return 0
 */
int bme280_get_press(char *data,char *cal,int32_t *tf,float *press){
	
	char press_data[16];
	char substr[5];
	// Get temperature raw data and calibration from BME sampled data
	strncpy(press_data,data,6);
	press_data[6] = '\0';

	// Convert data and calibration
	int32_t data_int;
	unsigned short cal_P1;
	signed short cal_P2,cal_P3,cal_P4,cal_P5,cal_P6,cal_P7,cal_P8,cal_P9;

	sscanf(press_data,"%x",&data_int);
	for(int i = 0; i < 9; i++){
		// Switch endianness
		substr[2] = cal[4*i];
		substr[3] = cal[4*i + 1];
		substr[0] = cal[4*i + 2];
		substr[1] = cal[4*i + 3];
		substr[4] = '\0';
		switch(i){
			case 0:
			sscanf(substr,"%hx",&cal_P1);
			break;
			case 1:
			sscanf(substr,"%hx",&cal_P2);
			break;
			case 2:
			sscanf(substr,"%hx",&cal_P3);
			break;
			case 3:
			sscanf(substr,"%hx",&cal_P4);
			break;
			case 4:
			sscanf(substr,"%hx",&cal_P5);
			break;
			case 5:
			sscanf(substr,"%hx",&cal_P6);
			break;
			case 6:
			sscanf(substr,"%hx",&cal_P7);

			break;
			case 7:
			sscanf(substr,"%hx",&cal_P8);
			break;
			case 8:
			sscanf(substr,"%hx",&cal_P9);
			break;
		}
	}
	data_int = data_int>>4;

	// Perform the compensation calculations
	int64_t v1_1,v2_1,v2_2,v2_3,v1_2,v1_3,p1,p2,v1_4,v2_4,p3;
	v1_1 = ((int64_t)tf[0])-128000;
	v2_1 = v1_1 * v1_1 * (int64_t)cal_P6;
	v2_2 = v2_1 + ((v1_1*(int64_t)cal_P5)<<17);
	v2_3 = v2_2 + (((int64_t)cal_P4)<<35);
	v1_2 = ((v1_1 * v1_1 * (int64_t)cal_P3)>>8) + ((v1_1*(int64_t)cal_P2)<<12);
	v1_3 = (((((int64_t)1)<<47)+v1_2))*((int64_t)cal_P1)>>33;
	if(v1_3 == 0){
		press[0] = 0;
		return 0; // avoid exception due to divide by zero
	}
	p1 = (int64_t)(1048576-data_int);
	p2 = (((p1<<31)-v2_3)*3125)/v1_3;
	v1_4 = (((int64_t)cal_P9)*(p2>>13)*(p2>>13)) >> 25;
	v2_4 = (((int64_t)cal_P8)*p2) >> 19;
	p3 = ((p2+v1_4+v2_4)>>8) + (((int64_t)cal_P7)<<4);
	uint32_t p4 = (uint32_t) p3;
  	press[0] = (float) (p4/256.0);
	return 0;
}

/**
 * Get Relative humidity measurement from BME280 (in the digitizer)
 *
 * @param data Data string from BME280
 * @param cal Calibration humidity string from BME280
 * @param tf Temperature parameter needed for relative humidity calculation
 * @param relhum Relative humidity measured
 *
 * @return 0
 */
int bme280_get_relhum(char *data,char *cal,int32_t *tf,float *relhum){
	
	char relhum_data[16];
	char substr[5];
	// Get temperature raw data and calibration from BME sampled data
	strncpy(relhum_data,data+12,4);
	relhum_data[4] = '\0';
	// Convert data and calibration
	int32_t data_int;
	unsigned char cal_H1, cal_H3;
	signed char cal_H6;
	signed short cal_H2, cal_H4, cal_H5;
	signed short cal_H41, cal_H42, cal_H51, cal_H52;
	sscanf(relhum_data,"%x",&data_int);
		// Switch endianness

			substr[0] = cal[0]; //0xA1
			substr[1] = cal[1];
			substr[2] = '\0';
			sscanf(substr,"%hhx",&cal_H1);
			substr[2] = cal[2]; //0xE1
			substr[3] = cal[3];
			substr[0] = cal[4]; //0xE2
			substr[1] = cal[5];
			substr[4] = '\0';
			sscanf(substr,"%hx",&cal_H2);
			substr[0] = cal[6]; //0xE3
			substr[1] = cal[7];
			substr[2] = '\0';
			sscanf(substr,"%hhx",&cal_H3);
			substr[0] = cal[8]; //0xE4
			substr[1] = cal[9];
			substr[2] = '\0';
			sscanf(substr,"%hx",&cal_H41);
			substr[0] = cal[10]; //0xE5
			substr[1] = cal[11];
			substr[2] = '\0';
			sscanf(substr,"%hx",&cal_H42);
			cal_H4 = ((cal_H41 << 4)& 0xFF0) + (cal_H42 & 0xF);
			cal_H51 = cal_H42;
			substr[0] = cal[12];  //0xE6
			substr[1] = cal[13];
			substr[2] = '\0';
			sscanf(substr,"%hx",&cal_H52);
			cal_H5 = ((cal_H51 >> 4) & 0x0F) + ((cal_H52 << 4) & 0xFF0);
			substr[0] = cal[14];  //0xE7
			substr[1] = cal[15];
			substr[2] = '\0';
			sscanf(substr,"%hhx",&cal_H6);
	//data_int = data_int>>4;

	// Perform the compensation calculations
	int32_t h1, h2, h3;
	h1 = (tf[0]-((int32_t)76800));
	h2 = (((((data_int<<14)-(((int32_t)cal_H4)<<20)-(((int32_t)cal_H5)*h1)) + ((int32_t)16384)) >> 15) * (((((((h1*((int32_t)cal_H6))>>10) * (((h1*((int32_t)cal_H3))>>11) + ((int32_t)32768))) >> 10) + ((int32_t)2097152)) * ((int32_t)cal_H2) + 8192) >> 14));
	h3 = (h2 - (((((h2>>15)*(h2>>15)) >> 7) * ((int32_t)cal_H1)) >> 4));
	h3 = MAX(h3,0);
	h3 = MIN(h3,419430400);

	relhum[0] = (float) (((uint32_t)h3>>12)/1024.0);

	return 0;
}

/**
 * Checks that the High Voltage, Low Voltage are connected 
 * In case they are not, no slow control tasks will be performed on them. This function is made to be run periodically
 *
 * @return always 0. There is one variable for each board that indicates if it is connected.
 */
int check_hv_lv_presence(){

	int serial_port_fd,n;
	char buffer[40];

	// Check if HV and LV are there
	sem_wait(&sem_hvlv);
	if(hv_lv_used){
		serial_port_fd = open(hv_rs485_driver,O_RDWR | O_NONBLOCK);
		flock(serial_port_fd, LOCK_EX);
		setup_serial_port(serial_port_fd);
		tcflush(serial_port_fd,TCIOFLUSH);
		write(serial_port_fd, "$BD:1,$CMD:MON,PAR:BDSNUM\r\n", strlen("$BD:1,$CMD:MON,PAR:BDSNUM\r\n"));
		usleep(1000000);
		n = read(serial_port_fd, buffer, sizeof(buffer));
		if(n > 0){
			buffer[n-2] = '\0';
			if(!hv_connected){
				strcpy(HV_SN,buffer + 12); // Take just serial number from the response, skipping \r and \n
				tcflush(serial_port_fd,TCIOFLUSH);
				write(serial_port_fd, "$BD:1,$CMD:MON,PAR:BDFREL\r\n", strlen("$BD:1,$CMD:MON,PAR:BDFREL\r\n"));
				usleep(1000000);
				n = read(serial_port_fd, buffer, sizeof(buffer));
				buffer[n-2] = '\0';
				strcpy(HV_FW,buffer + 12); // Take just firmware from the response, skipping \r and \n
				LOG_PRINTF("Hotplug event: HV has been detected: S/N %s FW %s \n",HV_SN, HV_FW);
				status_alarm_json("HV/LV","UART Lite 3", 99,0,"info","ON");
				hv_connected = 1;
			}
		}
		else{
			if(hv_connected){
				status_alarm_json("HV/LV","UART Lite 3", 99,0,"critical","OFF");
			}
			hv_connected = 0;
		}
		flock(serial_port_fd, LOCK_UN);
		close(serial_port_fd);


		serial_port_fd = open(lv_rs485_driver,O_RDWR | O_NONBLOCK);
		flock(serial_port_fd, LOCK_EX);
		setup_serial_port(serial_port_fd);
		tcflush(serial_port_fd,TCIOFLUSH);
		write(serial_port_fd, "$BD:0,$CMD:MON,PAR:BDSNUM\r\n", strlen("$BD:0,$CMD:MON,PAR:BDSNUM\r\n"));
		usleep(1000000);
		n = read(serial_port_fd, buffer, sizeof(buffer));
		if(n > 0){
			buffer[n-2] = '\0';
			if(!lv_connected){
				strcpy(LV_SN,buffer + 12); // Take just serial number from the response, skipping \r and \n
				tcflush(serial_port_fd,TCIOFLUSH);
				write(serial_port_fd, "$BD:0,$CMD:MON,PAR:BDFREL\r\n", strlen("$BD:0,$CMD:MON,PAR:BDFREL\r\n"));
				usleep(1000000);
				n = read(serial_port_fd, buffer, sizeof(buffer));
				buffer[n-2] = '\0';
				strcpy(LV_FW,buffer + 12); // Take just firmware from the response, skipping \r and \n
				LOG_PRINTF("Hotplug event: LV has been detected: S/N %s FW %s \n", LV_SN, LV_FW);
				status_alarm_json("HV/LV","UART Lite 3", 99,0,"info","ON");
				lv_connected = 1;
			}
		}
		else{
			if(lv_connected){
				status_alarm_json("HV/LV","UART Lite 3", 99,0,"critical","OFF");
			}
			lv_connected = 0;
		}
		tcflush(serial_port_fd,TCIOFLUSH);
		flock(serial_port_fd, LOCK_UN);
		close(serial_port_fd);
	}
	sem_post(&sem_hvlv);

	return 0;
}

/**
 * Checks that both Digitizers board are connected 
 * In case they are not, no slow control tasks will be performed on them. This function is made to be run periodically
 *
 * @return always 0. There is one variable for each board that indicates if it is connected.
 */
int check_digs_presence(){

	int serial_port_fd,n;
	char buffer[40];
	// Check if Dig0 and Dig1 are there
	CCOPacket pkt(COPKT_DEFAULT_START, COPKT_DEFAULT_STOP, COPKT_DEFAULT_SEP);
	if(dig0_used){
		sem_wait(&sem_dig0);

		serial_port_fd = open("/dev/ttyUL1",O_RDWR | O_NONBLOCK);
		flock(serial_port_fd, LOCK_EX);
		setup_serial_port(serial_port_fd);
		tcflush(serial_port_fd,TCIOFLUSH);
		// Check digitizer with empty command to see if errno is received. If anything else than COPACKET error is received, the digitizer firmware is not compatible
		strcpy(buffer,"$#");
		write(serial_port_fd, buffer, strlen(buffer));
		usleep(100000);
		n = read(serial_port_fd, buffer, sizeof(buffer));
		buffer[n] = '\0';
		flock(serial_port_fd, LOCK_UN);
		sem_post(&sem_dig0);
		if(n > 0){
			if(!dig0_connected){
				pkt.LoadString(buffer);
				int16_t cmd_id = pkt.GetNextFiedlAsCOMMAND(HkDigCmdList);
				if(cmd_id == HKDIG_ERRO){
					pkt.CreatePacket(buffer, HkDigCmdList.CmdList[HKDIG_GET_GW_VER].CmdString);
					flock(serial_port_fd, LOCK_EX);
					write(serial_port_fd, buffer, strlen(buffer));
					usleep(100000);
					n = read(serial_port_fd, buffer, sizeof(buffer));
					flock(serial_port_fd, LOCK_UN);
					buffer[n] = '\0';
					char* gw_ver_str;
					gw_ver_str = pkt.GetNextField();
					strcpy(DIG0_SN,gw_ver_str); // Digitizer gateway is in hex format
					LOG_PRINTF("Hotplug event: Digitizer 0 has been detected GW Ver %s\n",DIG0_SN);
					status_alarm_json("DIG0","Serial Port", 99,0,"info","ON");
					dig0_connected = 1;
					dig_get_calib_values(DIGITIZER_0);
				}
				else{
					LOG_PRINTF("WARNING: Digitizer 0 is using a non compatible firmware\n");
				}
			}
		}
		else{
			if(dig0_connected){
				status_alarm_json("DIG0","Serial Port", 99,0,"critical","OFF");
			}
			dig0_connected = 0;
		}
		close(serial_port_fd);
	}

	if(dig1_used){
		sem_wait(&sem_dig1);
		serial_port_fd = open("/dev/ttyUL2",O_RDWR | O_NONBLOCK);
		flock(serial_port_fd, LOCK_EX);
		setup_serial_port(serial_port_fd);
		tcflush(serial_port_fd,TCIOFLUSH);

		// Check with empty command to see if errno is received. If anything else than COPACKET error is received, the digitizer firmware is not compatible
		strcpy(buffer,"$#");
		write(serial_port_fd, buffer, strlen(buffer));
		usleep(100000);
		n = read(serial_port_fd, buffer, sizeof(buffer));
		flock(serial_port_fd, LOCK_UN);
		sem_post(&sem_dig1);
		if(n > 0){
			if(!dig1_connected){
				pkt.LoadString(buffer);
				int16_t cmd_id = pkt.GetNextFiedlAsCOMMAND(HkDigCmdList);
				if(cmd_id == HKDIG_ERRO){
					pkt.CreatePacket(buffer, HkDigCmdList.CmdList[HKDIG_GET_GW_VER].CmdString);
					flock(serial_port_fd, LOCK_EX);
					write(serial_port_fd, buffer, strlen(buffer));
					usleep(100000);
					n = read(serial_port_fd, buffer, sizeof(buffer));
					flock(serial_port_fd, LOCK_UN);
					buffer[n] = '\0';
					char* gw_ver_str;
					gw_ver_str = pkt.GetNextField();
					strcpy(DIG1_SN,gw_ver_str); // Digitizer gateway is in hex format	
					LOG_PRINTF("Hotplug event: Digitizer 1 has been detected GW Ver %s\n",DIG1_SN);
					status_alarm_json("DIG1","Serial Port", 99,0,"info","ON");
					dig1_connected = 1;
					dig_get_calib_values(DIGITIZER_1);
				}
				else{
					LOG_PRINTF("WARNING: Digitizer 1 is using a non compatible firmware\n");
				}
			}
		}
		else{
			if(dig1_connected){
				status_alarm_json("DIG1","Serial Port", 99,0,"critical","OFF");
			}
			dig1_connected = 0;
		}
		close(serial_port_fd);
	}
	return 0;
}

/**
 * Retrieves the calibration values from the specified digitizer.
 *
 * This function sends commands to the digitizer to get the calibration variables, which are read-only variables written by the BME280 manufacturer.
 *
 * @param dig_num The digitizer number from which to retrieve the calibration values.
 *
 * @return 0 on success, or an error code on failure.
 */
int dig_get_calib_values(int dig_num){
	char digcmd[32];
	char dig_response[64];
	int32_t commands[3]= {HKDIG_GET_BME_TCAL,HKDIG_GET_BME_HCAL,HKDIG_GET_BME_PCAL};
	char *temp;
	char calT[64];
	char calH[64];
	char calP[64];
	CCOPacket pkt(COPKT_DEFAULT_START, COPKT_DEFAULT_STOP, COPKT_DEFAULT_SEP);
	
	// Get Calibration variables from digitizers. They are read only variables written by the BME280 manufacturer
	for(int i = 0; i < 3; i++){
		pkt.CreatePacket(digcmd, HkDigCmdList.CmdList[commands[i]].CmdString);
		dig_command_handling(dig_num, digcmd, dig_response);
		pkt.LoadString(dig_response);
		int32_t cmdIdx = pkt.GetNextFiedlAsCOMMAND(HkDigCmdList);
		switch(i){
			case 0:
			temp = pkt.GetNextField();
			strcpy(calT,temp);
			break;
			case 1:
			temp = pkt.GetNextField();
			strcpy(calH,temp);
			break;
			case 2:
			temp = pkt.GetNextField();
			strcpy(calP,temp);
			break;
		}
	}

	switch(dig_num){
		case DIGITIZER_0:
			strcpy(dig0_calT,calT);
			strcpy(dig0_calH,calH);
			strcpy(dig0_calP,calP);
			break;
		case DIGITIZER_1:
			strcpy(dig1_calT,calT);
			strcpy(dig1_calH,calH);
			strcpy(dig1_calP,calP);
			break;
		default:
			return -EINVAL;
	}	
	return 0;
}
/**
 * Handles segmentation fault signals, prints backtrace
 *
 * @param sig Signal ID, should be -11 (SEGV)
 *
 * @return this function should not return,it quits the program executing exit
 */
void segmentation_handler(int sig) {
	void *array[10];
	  size_t size;

	  // get void*'s for all entries on the stack
	  size = backtrace(array, 10);
	  // print out all the frames to stderr
	  fprintf(stderr, "Error: signal %d:\n", sig);
	  backtrace_symbols_fd(array, size, STDERR_FILENO);
	  exit(1);
}
/**  
 * Reads a value from a UIO register
 *
 * @param reg Register to read from
 * @param val Pointer to store the read value
 *
 * @return 0 if successful, negative error code otherwise
 */
int read_uio(int reg, void* val){
	unsigned int uio_addr;
	unsigned int uio_size;
	FILE * size_gpio;
	FILE * size_addr;
	void *ptr;

    int GPIO_UIO = open("/dev/uio4", O_RDWR);
    if (GPIO_UIO < 0) {
      perror("UIO Open Error:");

    }

    size_gpio = fopen(UIO_SIZE, "r");
    if (size_gpio == NULL){
        perror("UIO Size Open Error:");
    }
    fscanf(size_gpio,"0x%16X",&uio_size);
    DEBUG_PRINTF_2("size of UIO Memory: 0x%x\n",uio_size);
	fclose(size_gpio);

    size_addr = fopen(UIO_ADDR, "r");
    if (size_addr == NULL){
        perror("UIO Addr Open Error:");
    }
    fscanf(size_addr,"0x%16X",&uio_addr);
    DEBUG_PRINTF_2("address of UIO Memory: 0x%x\n",uio_addr);
	fclose(size_addr);


    ptr = mmap(NULL, uio_size, PROT_READ|PROT_WRITE, MAP_SHARED, GPIO_UIO, 0);
    if (ptr == MAP_FAILED) {
       perror("mmap error:");
     }
	uint8_t *p = (uint8_t *)ptr + uio_axi_regs[reg].offset;

	if (p == NULL) {
		perror("UIO Memory Map Error:");
		return -EINVAL;
	}

	// Read the value from the register
	switch(uio_axi_regs[reg].size) {
		case 4:
			*((uint8_t *)val) = *((uint8_t *)p) & 0x0F;
			DEBUG_PRINTF_2("Read 1 nibble from reg %d: %u\n", reg, *((uint8_t *)val));
			break;
		case 8:
			*((uint8_t *)val) = *((uint8_t *)p);
			DEBUG_PRINTF_2("Read 1 byte from reg %d: %u\n", reg, *((uint8_t *)val));
			break;
		case 16:
			*((uint16_t *)val) = *((uint16_t *)p);
			DEBUG_PRINTF_2("Read 2 bytes from reg %d: %u\n", reg, *((uint16_t *)val));
			break;
		case 32:
			*((uint32_t *)val) = *((uint32_t *)p);
			DEBUG_PRINTF_2("Read 4 bytes from reg %d: %u\n", reg, *((uint32_t *)val));
			break;
		default:
			DEBUG_PRINTF_2("Invalid register size for reg %d\n", reg);
			return -EINVAL;
	}

	munmap(ptr, uio_size);
	close(GPIO_UIO);
    return 0;
}

/* * Writes a value to a UIO register
 *
 * @param reg Register to write to
 * @param val Pointer to the value to write
 *
 * @return 0 if successful, negative error code otherwise
 */
int write_uio(int reg, uint32_t val){
	unsigned int uio_addr;
	unsigned int uio_size;
	FILE * size_gpio;
	FILE * size_addr;
	void *ptr;

	int GPIO_UIO = open(UIO_DEV, O_RDWR);
	if (GPIO_UIO < 0) {
	  perror("UIO Open Error:");
	}

	size_gpio = fopen(UIO_SIZE, "r");
	if (size_gpio == NULL){
		perror("UIO Size Open Error:");
	}
	fscanf(size_gpio,"0x%16X",&uio_size);
	DEBUG_PRINTF_2("size of UIO Memory: 0x%x\n",uio_size);
	fclose(size_gpio);

	size_addr = fopen(UIO_ADDR, "r");
	if (size_addr == NULL){
		perror("UIO Addr Open Error:");
	}
	fscanf(size_addr,"0x%16X",&uio_addr);
	DEBUG_PRINTF_2("address of UIO Memory: 0x%x\n",uio_addr);
	fclose(size_addr);

	ptr = mmap(NULL, uio_size, PROT_READ|PROT_WRITE, MAP_SHARED, GPIO_UIO, 0);
	if (ptr == MAP_FAILED) {
	   perror("mmap error:");
	 }
	uint8_t *p = (uint8_t *)ptr + uio_axi_regs[reg].offset;

	if (p == NULL) {
		perror("UIO Memory Map Error:");
		return -EINVAL;
	}

	// Write the value to the register
	switch(uio_axi_regs[reg].size) {
		case 4:
			*((uint8_t *)p) = (uint8_t)val & 0x0F;
			DEBUG_PRINTF_2("Wrote 1 nibble to reg %d: %u\n", reg, (uint8_t)val);
			break;
		case 8:
			*((uint8_t *)p) = (uint8_t)val;
			DEBUG_PRINTF_2("Wrote 1 byte to reg %d: %u\n", reg, (uint8_t)val);
			break;
		case 16:
			*((uint16_t *)p) = (uint16_t)val;
			DEBUG_PRINTF_2("Wrote 2 bytes to reg %d: %u\n", reg, (uint16_t)val);
			break;
		case 32:
			*((uint32_t *)p) = (uint32_t)val;
			DEBUG_PRINTF_2("Wrote 4 bytes to reg %d: %u\n", reg, (uint32_t)val);
			break;
		default:
			DEBUG_PRINTF_2("Invalid register size for reg %d\n", reg);
			return -EINVAL;
	}

	munmap(ptr, uio_size);
	close(GPIO_UIO);
    return 0;
}

/**
 * Get current timestamp in milliseconds
 *
 * @return Timestamp in milliseconds
 */
uint64_t timestamp_ms(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_REALTIME, &ts);

    return (uint64_t)ts.tv_sec * 1000ULL +
           ts.tv_nsec / 1000000ULL;
}
/** @} */
}
