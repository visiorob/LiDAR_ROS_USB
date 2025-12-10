#include <string.h>
#include <stdio.h>
#include <unistd.h>
#include <math.h>

#include "esp_log.h"
#include "esp_system.h"
#include "esp32s2_usbcdc_logging.h"
#include "esp32s2_usbcdc_transport.h"

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"

#include "driver/uart.h"
#include "driver/gpio.h"
#include "driver/ledc.h"

// #define SIMULATE_LIDAR2
#ifdef SIMULATE_LIDAR
	#include "amostras_LiDAR.h"
#endif
#ifdef SIMULATE_LIDAR2
	#include "amostras_LiDAR2.h"
#endif

#include <rcl/error_handling.h>
#include <rcl/rcl.h>
#include <rclc/executor.h>
#include <rclc/rclc.h>
#include <rmw_microxrcedds_c/config.h>
#include <sensor_msgs/msg/laser_scan.h>
#include <std_msgs/msg/bool.h>
#include <std_msgs/msg/float32.h>


#include <uros_network_interfaces.h>
#include <std_msgs/msg/int32.h>

#ifdef CONFIG_MICRO_ROS_ESP_XRCE_DDS_MIDDLEWARE
#include <rmw_microros/rmw_microros.h>
#endif

#define DOMAIN_ID 0
#define TIMER_PERIOD 200

#define LIDAR_SPEED_IN_BUFFER 8

#define NODE_NAME "esp32_S3_Lidar_Sensor"
#define LASER_TOPIC_NAME "/scan"
#define MOTOR_STATUS_TOPIC_NAME "/lidar_motor_status"
#define MOTOR_SPEED_TOPIC_NAME "/lidar_motor_speed"

#define NUMBER_OF_HANDLES 3

#define TAG_CALLBACK "TIMER_CALLBACK"
#define TAG_MAIN "MAIN"
#define TAG_TASK "MICRO_ROS"

const int uart_buffer_size = (1024 * 2);
QueueHandle_t uart_queue;

uart_config_t uart_config = {
	.baud_rate = 115200,
	.data_bits = UART_DATA_8_BITS,
	.parity    = UART_PARITY_DISABLE,
	.stop_bits = UART_STOP_BITS_1,
	.flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
	.source_clk = UART_SCLK_DEFAULT,
};


float dangleZero;
double dinitialAngle;

float intencity[100];
uint16_t distance[100];
float ddistance[100];
uint8_t NDataPoints;

#define ANGLE_MIN       0.0f
#define ANGLE_MAX       (360.0f-1.0f) * (float)M_PI / 180.0f
#define ANGLE_INCREMENT 1 * (float)M_PI / 180.0f // 0.0174533

#define ANGLE_PER_PACKAGE         2250

float ros_intencity[16];
float ros_distance[16];

typedef struct {
    float distances[360];
    float intensities[360];
} lidar_data_t;

typedef struct {
	uint16_t data_size;
	uint16_t zero_displacement;
	uint16_t angle;
    uint16_t distances[16];
    uint8_t intensities[16];
} processed_lidar_data_t;

static float ranges_buffer[16];
static float intensities_buffer[16];

static float zero_ranges[1] = {0};
static float zero_intensities[1] = {0};

QueueHandle_t lidar_queue;

QueueHandle_t lidar_data_queue;

QueueHandle_t speed_queue;

QueueHandle_t processed_lidar_data_queue;

typedef struct {
    uint8_t lidar_data[200];
} lidar_data_recieved_t;

QueueHandle_t velocity_queue;

SemaphoreHandle_t ros_semaphore;
 
// Check for error in micro-ROS initialization, aborting the process
#define RCCHECK(fn) {                                                         					 		\
    rcl_ret_t temp_rc = fn;                                                    					 		\
    if ((temp_rc != RCL_RET_OK)) {                                            					 		\
      	ESP_LOGE("RCCHECK", "Failed status on line %d: %d. Aborting.\n", __LINE__, (int)temp_rc);		\
      	vTaskDelete(NULL);                                                    					 		\
    }                                                                         					 		\
}

// Check for error in micro-ROS initialization, continuing the process
#define RCSOFTCHECK(fn) {                                                                              	\
    rcl_ret_t temp_rc = fn;                                                                            	\
    if ((temp_rc != RCL_RET_OK)) {                                            						   	\
      	ESP_LOGW("RCSOFTCHECK","Failed status on line %d: %d. Continuing.\n", __LINE__, (int)temp_rc); 	\
    }                                                                                                  	\
}

rcl_publisher_t Laser_publisher; // LaserScan Publisher
rcl_publisher_t motor_status_publisher; // motor status publisher
rcl_publisher_t motor_speed_publisher; // motor speed publisher
sensor_msgs__msg__LaserScan scan_msg; //Lidar message
float ros_scan_ranges_data[360];
float ros_scan_intensities_data[360];
float scan_ranges_data[360];
float scan_intensities_data[360];
std_msgs__msg__Bool motor_speed_ok_msg; // Motor speed status message
std_msgs__msg__Float32 motor_speed_msg; // Motor speed message


void timer_callback(rcl_timer_t *timer, int64_t last_call_time) {
	RCLC_UNUSED(last_call_time);

	lidar_data_t data;
	lidar_data_t final_data;
	
	if (timer != NULL) {
		// ESP_LOGI("ROS", "Tentando enviar a mensagem");
		// ESP_LOGI("ROS", "ok");

		// ESP_LOGI("ROS", "Inicio do envio");
		if (xSemaphoreTake(ros_semaphore, portMAX_DELAY) == pdTRUE)
		{
			if (rcl_publish(&Laser_publisher, &scan_msg, NULL) != RCL_RET_OK) 
			{
				ESP_LOGW("ROS", "Falha ao transimtir o scaner");
				rmw_uros_sync_session(1000);
			}
			xSemaphoreGive(ros_semaphore);
		}
		scan_msg.ranges.size = 0;
		scan_msg.intensities.size = 0;
		scan_msg.ranges.data = 0;
		scan_msg.intensities.data = 0;

		// ESP_LOGI("ROS", "Fim do envio");
	}
}
 
void micro_ros_task(void * arg)
{
	rcl_allocator_t allocator = rcl_get_default_allocator(); // Initialize allocator
	rclc_support_t support = {0}; // Initialize support
	rcl_init_options_t init_options = rcl_get_zero_initialized_init_options(); // Initialize init_options
	sensor_msgs__msg__LaserScan__init(&scan_msg);

	// Initialize init_options
	RCCHECK(rcl_init_options_init(&init_options, allocator));

	// Set domain id
	RCCHECK(rcl_init_options_set_domain_id(&init_options, DOMAIN_ID));
	
	// Initialize support with options
	RCCHECK(rclc_support_init_with_options(&support, 0, NULL, &init_options, &allocator));
	
	// Create node
	rcl_node_t node = rcl_get_zero_initialized_node();
	rcl_node_options_t node_ops = rcl_node_get_default_options();
	RCCHECK(rclc_node_init_with_options(&node, NODE_NAME, "", &support, &node_ops));
	
	// create publisher
	RCCHECK(rclc_publisher_init_default(
			&Laser_publisher,
			&node,
			ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, LaserScan),
			LASER_TOPIC_NAME));

	// create timer,
	ESP_LOGI("ROS", "Cria o Timer!");
	rcl_timer_t timer;
	RCCHECK(rclc_timer_init_default2(
			&timer, 
			&support, 
			RCL_MS_TO_NS(TIMER_PERIOD), 
			timer_callback, 
			true));

	// create executor
	rclc_executor_t executor;
	RCCHECK(rclc_executor_init(&executor, &support.context, NUMBER_OF_HANDLES, &allocator));

	// Add timer to executor
	RCCHECK(rclc_executor_add_timer(&executor, &timer));

	rcl_ret_t spin_ret; // Return code for spin

	while (true) {
		spin_ret = rclc_executor_spin_some(&executor, RCL_MS_TO_NS(100));
		if (spin_ret != RCL_RET_OK) {
			ESP_LOGE(TAG_TASK, "rclc_executor_spin_some() failed");
		}
		usleep(10000);
	}
	
	// Free resources
	RCCHECK(rcl_publisher_fini(&Laser_publisher, &node));
	RCCHECK(rcl_publisher_fini(&motor_status_publisher, &node));
	RCCHECK(rcl_publisher_fini(&motor_speed_publisher, &node));
	RCCHECK(rcl_node_fini(&node));
	ESP_LOGE(TAG_TASK, "Task finished");
	
	vTaskDelete(NULL);
}

void speed_control(void * arg)
{
	uint8_t recived_speed;
	const uint8_t speed_set_point = 82; // Velocidade alvo do motor em RPM
	uint32_t PWM_Duty = 8191;

	ledc_timer_config_t ledc_timer = {
        .speed_mode       = LEDC_LOW_SPEED_MODE,
        .timer_num        = LEDC_TIMER_0,
        .duty_resolution  = LEDC_TIMER_13_BIT,
        .freq_hz          = 4000,  // Set output frequency at 4 kHz
        .clk_cfg          = LEDC_AUTO_CLK
    };
	ESP_ERROR_CHECK(ledc_timer_config(&ledc_timer));

	ledc_channel_config_t ledc_channel = {
        .speed_mode     = LEDC_LOW_SPEED_MODE,
        .channel        = LEDC_CHANNEL_0,
        .timer_sel      = LEDC_TIMER_0,
        .intr_type      = LEDC_INTR_DISABLE,
        .gpio_num       = 8,
        .duty           = 0, // Set duty to 0%
        .hpoint         = 0
    };
	ESP_ERROR_CHECK(ledc_channel_config(&ledc_channel));

	ESP_ERROR_CHECK(ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0, PWM_Duty));
	ESP_ERROR_CHECK(ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0));


	while (true) {
		if (xQueueReceive(speed_queue, (void *)&recived_speed, (TickType_t)portMAX_DELAY)) {
			ESP_LOGI("Speed", "A velocidade do motor é: %d", recived_speed);
		}

		PWM_Duty += (speed_set_point - recived_speed);
		
		if (PWM_Duty > 8191)
		{
			PWM_Duty = 8191;
		}
		if (PWM_Duty < 100)
		{
			PWM_Duty = 100;
		}

		ESP_ERROR_CHECK(ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0, PWM_Duty));
		ESP_ERROR_CHECK(ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0));


	}
	
	ESP_LOGE("Speed", "Task finished");
	
	vTaskDelete(NULL);
}

#ifdef SIMULATE_LIDAR
	void Simulate_Lidar(void * arg)
	{
		ESP_ERROR_CHECK(uart_driver_install(UART_NUM_2, uart_buffer_size, uart_buffer_size, 10, &uart_queue, 0));
		ESP_ERROR_CHECK(uart_param_config(UART_NUM_2, &uart_config));
		ESP_ERROR_CHECK(uart_set_pin(UART_NUM_2, GPIO_NUM_14, GPIO_NUM_15, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));

		ESP_LOGI("TX_UART", "Iniciando a transmissão de amostras do LIDAR na UART2");

		while (1)
		{
			vTaskDelay(pdMS_TO_TICKS(1000));
			uart_write_bytes(UART_NUM_2, (const char *)amostra, sizeof(amostra));
		}
	}
#endif
#ifdef SIMULATE_LIDAR2
	void Simulate_Lidar2(void * arg)
	{
		ESP_ERROR_CHECK(uart_driver_install(UART_NUM_2, uart_buffer_size, uart_buffer_size, 10, &uart_queue, 0));
		ESP_ERROR_CHECK(uart_param_config(UART_NUM_2, &uart_config));
		ESP_ERROR_CHECK(uart_set_pin(UART_NUM_2, GPIO_NUM_14, GPIO_NUM_15, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));

		ESP_LOGI("TX_UART", "Iniciando a transmissão de amostras do LIDAR na UART2");

		while (1)
		{
			for (int i = 0; i < LINHAS; i++)
			{
				vTaskDelay(pdMS_TO_TICKS(10));
				uart_write_bytes(UART_NUM_2, (const char *)amostra[i], sizeof(amostra[i]));
			}
		}
	}
#endif

void ROS_message_builder(void * arg)
{
	processed_lidar_data_t raw_data_package;
	lidar_data_t to_ros_message;
	uint16_t actual_angle = 0;

	scan_msg.header.frame_id.data = (char*)"base_laser";
    scan_msg.header.frame_id.size = strlen("base_laser");
    scan_msg.angle_min = ANGLE_MIN;
    scan_msg.angle_max = ANGLE_MAX;
    scan_msg.angle_increment = ANGLE_INCREMENT;
    scan_msg.range_min = 0.05f;
    scan_msg.range_max = 8.5f;

	// memset(&to_ros_message, 0, sizeof(lidar_data_t));
	
	ESP_LOGI("Builder", "Iniciando a tarefa que monta os pacotes ROS");

	while (1)
	{
		if( xQueueReceive(processed_lidar_data_queue, &raw_data_package, portMAX_DELAY ) == pdPASS ) // Trava até que chegue dados pela fila
        {
			// ESP_LOGI("Builder", "Recebe!");
			if (actual_angle > raw_data_package.angle)
			{
				scan_msg.ranges.size = 360;
				scan_msg.intensities.size = 360;
				scan_msg.ranges.data = scan_ranges_data;
				scan_msg.intensities.data = scan_intensities_data;
			}

			// ESP_LOGI("Builder", "Inicio do vetor");
			if (xSemaphoreTake(ros_semaphore, portMAX_DELAY) == pdTRUE)
			{
				for(int i = 0; i < raw_data_package.data_size; i++)
				{
					float fangle = (raw_data_package.angle * 0.01) + (i * (22.5/(raw_data_package.data_size-1))); // Calcula o ângulo do ponto atual
					int angle_index = (int)floor(fangle + 0.5); // Arredonda o ângulo para o índice mais próximo
					scan_ranges_data[360-angle_index] = raw_data_package.distances[i]*0.00025;
					scan_intensities_data[360-angle_index] = raw_data_package.intensities[i];

				}
				xSemaphoreGive(ros_semaphore);
			}
			// ESP_LOGI("Builder", "Fim do vetor");

			// ESP_LOGI("Builder", "Atual %d, Chegou %d",actual_angle, raw_data_package.angle);
			actual_angle = raw_data_package.angle;
		}
	}
}

void process_data(void * arg)
{
	lidar_data_recieved_t lidar_data_recieved;
	processed_lidar_data_t processed_data;

	uint8_t version;
	uint8_t type;
	uint8_t command;
	uint16_t dataSize;
	uint8_t velocity;
	int16_t angleZero;
	int16_t initialAngle;

	ESP_LOGI("Process", "Iniciando o processamento de dados do LIDAR");

	while (1)
	{
		if( xQueueReceive(lidar_data_queue, &lidar_data_recieved, portMAX_DELAY ) == pdPASS )
        {
			version = lidar_data_recieved.lidar_data[3];
			type = lidar_data_recieved.lidar_data[4];
			command = lidar_data_recieved.lidar_data[5];
			dataSize = (lidar_data_recieved.lidar_data[6] << 8) | lidar_data_recieved.lidar_data[7];
			xQueueOverwrite(speed_queue, &lidar_data_recieved.lidar_data[LIDAR_SPEED_IN_BUFFER]);

			switch (command)
			{
				case 0xAD: // Resposta de velocidade OK
					//ESP_LOGI("Process", "Comando 0xAD");

					processed_data.data_size = ((lidar_data_recieved.lidar_data[6] << 8) | lidar_data_recieved.lidar_data[7])/3; // Cada ponto de dados tem 3 bytes (intensidade 1 byte, distância 2 bytes)
					ESP_LOGE("Dados", "T dados é: %d", processed_data.data_size);
					processed_data.zero_displacement = (lidar_data_recieved.lidar_data[9] << 8) | lidar_data_recieved.lidar_data[10]; // Deslocamento do zero nas posições 6 e 7
					processed_data.angle = (lidar_data_recieved.lidar_data[11] << 8) | lidar_data_recieved.lidar_data[12]; // Ângulo inicial nas posições 8 e 9
					uint8_t position = 0;
					for(int i = 0; i < dataSize-5; i+=3){ // -5 para retirar os 5 bytes do cabeçalho (velocidade 1 byte, zero_displacemente 2 bytes, angle 2 bytes). Os 2 bytes do checksum não são considerados pois não estão no dataSize
						processed_data.intensities[position] = lidar_data_recieved.lidar_data[13 + i]; // Intensidade nas posições 13, 16, 19, ..., 13 + (dataSize-3)
						processed_data.distances[position] = (lidar_data_recieved.lidar_data[14 + i] << 8) | lidar_data_recieved.lidar_data[15 + i]; // Distância nas posições 14-15, 17-18, 20-21, ..., 13 + (dataSize-2) e 13 + (dataSize-1)
						position++;
					}
					if( xQueueSend(processed_lidar_data_queue, &processed_data,( TickType_t ) 10 ) != pdPASS )
					{
						ESP_LOGW("Process", "Queue está cheia!");
					}
					break;
					
				case 0xAE: // Resposta de erro de velocidade
					ESP_LOGW("Process", "Erro de velocidade do LIDAR");
					break;

				default:
					ESP_LOGW("UART", "Comando desconhecido: %02X", command);
					break;
			}
        }
	}
}

void Recieve_LiDAR_Data(void * arg)
{
	typedef enum {
		STATE_WAIT_HEADER,
		STATE_WAIT_LENGTH,
		STATE_WAIT_PAYLOAD,
		STATE_WAIT_CHECKSUM
	} parser_state_t;

	parser_state_t state = STATE_WAIT_HEADER;

	uart_event_t UART_event;
	uint8_t startFrame;
	uint8_t buffer_rx[200];
	lidar_data_recieved_t lidar_data;
	uint16_t data_index = 0;
	uint16_t frameSize = 0;
	uint8_t NByteRead;
	uint8_t checkSumBuffer[2];
	uint16_t checkSum;
	uint16_t calculatedCheckSum = 0;

    ESP_ERROR_CHECK(uart_driver_install(UART_NUM_1, uart_buffer_size, uart_buffer_size, 10, &uart_queue, 0));
    ESP_ERROR_CHECK(uart_param_config(UART_NUM_1, &uart_config));
    ESP_ERROR_CHECK(uart_set_pin(UART_NUM_1, GPIO_NUM_48, GPIO_NUM_47, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));

	ESP_LOGI("RX_UART", "Pronto para receber dados do LIDAR na UART1");

    while (1)
    {
		if (xQueueReceive(uart_queue, (void *)&UART_event, (TickType_t)portMAX_DELAY)) {
			// ESP_LOGI("UART", "Recebido %d bytes", UART_event.size);

			switch (UART_event.type)
			{
				case UART_DATA: 
					{
						int len = uart_read_bytes(UART_NUM_1, buffer_rx, UART_event.size, pdMS_TO_TICKS(20));

						for (int i = 0; i < len; i++) {
							// Processa cada byte recebido
							switch (state) {
								// Checa o byte de início do quadro
								case STATE_WAIT_HEADER:
									if (buffer_rx[i] == 0xAA) {
										data_index = 0;
										lidar_data.lidar_data[data_index++] = buffer_rx[i];
										state = STATE_WAIT_LENGTH;
										calculatedCheckSum = 0xAA; // Inicializa o checksum com o byte de início
										// ESP_LOGI("UART", "Inicio de quadro detectado");
									}
									break;
								
								// Obtem o tamanho do quadro
								case STATE_WAIT_LENGTH:
									lidar_data.lidar_data[data_index++] = buffer_rx[i];
									if (data_index >= 3) {
										frameSize = (lidar_data.lidar_data[1] << 8) | lidar_data.lidar_data[2];
										if (frameSize < 7 || frameSize > sizeof(lidar_data)) {
											ESP_LOGE("UART", "Tamanho do quadro inválido: %d", frameSize);
											state = STATE_WAIT_HEADER; // Reinicia se o tamanho for inválido
										} else {
											state = STATE_WAIT_PAYLOAD;
											// ESP_LOGI("UART", "Tamanho de quadro: %d", frameSize);

										}
									}
									calculatedCheckSum += buffer_rx[i];
									break;

								// Armazena o payload do quadro
								case STATE_WAIT_PAYLOAD:
									lidar_data.lidar_data[data_index++] = buffer_rx[i];
									if (data_index >= frameSize) {
										state = STATE_WAIT_CHECKSUM;
									}
									calculatedCheckSum += buffer_rx[i];
									break;

								// Verifica o checksum
								case STATE_WAIT_CHECKSUM:
									lidar_data.lidar_data[data_index++] = buffer_rx[i];
									if (data_index >= frameSize + 2) {
										checkSum = (lidar_data.lidar_data[data_index-2] << 8) | lidar_data.lidar_data[data_index-1];
										if (calculatedCheckSum == checkSum) {
											// Pacote completo e checksum válido
											if( xQueueSend(lidar_data_queue, &lidar_data,( TickType_t ) 10 ) != pdPASS )
											{
												ESP_LOGW("RECIVER", "Queue está cheia!");
											}
										} else {
											ESP_LOGE("UART", "Checksum inválido! Calculado: %d, Recebido: %d", calculatedCheckSum, checkSum);
										}
										state = STATE_WAIT_HEADER; // Reinicia para o próximo quadro
									}
									break;

								default:
									state = STATE_WAIT_HEADER; // Reinicia se o estado for desconhecido
									break;
							}
						}
					}
					break;
				case UART_FIFO_OVF:
					ESP_LOGW("UART", "UART FIFO Overflow");
					uart_flush_input(UART_NUM_1);
					xQueueReset(uart_queue);
					state = STATE_WAIT_HEADER;
					break;
				
				case UART_BUFFER_FULL:
					ESP_LOGW("UART", "UART Buffer Full");
					uart_flush_input(UART_NUM_1);
					xQueueReset(uart_queue);
					state = STATE_WAIT_HEADER;
					break;

				default:
					ESP_LOGW("UART", "Evento UART: %d", UART_event.type);
					break;
			}
		}
	}
}

static tinyusb_cdcacm_itf_t cdc_port = TINYUSB_CDC_ACM_0; // interface USB-CDC
 
void app_main(void) {
 
// Initialize logging over USB-CDC
#if (CONFIG_TINYUSB_CDC_COUNT >= 2)
	if (esp32s2_usbcdc_logging_init() == ESP_OK) {
		ESP_LOGI(TAG_MAIN, "USB-CDC Logging initialized");
	}
#endif

// Set micro-ROS custom transport layer
#if defined(RMW_UXRCE_TRANSPORT_CUSTOM)
	rmw_ret_t ret = rmw_uros_set_custom_transport(
					true, 
					(void *)&cdc_port, 
					esp32s2_usbcdc_open, 
					esp32s2_usbcdc_close,
					esp32s2_usbcdc_write, 
					esp32s2_usbcdc_read);
	
	if (ret != RMW_RET_OK) {
		ESP_LOGE(TAG_MAIN, "Fail to set micro-ROS custom transport layer");
		return;
	}
#else
#error micro-ROS transports misconfigured
#endif // RMW_UXRCE_TRANSPORT_CUSTOM

	lidar_queue = xQueueCreate(1, sizeof(lidar_data_t)); // Dados que serão publicados no tópico do LaserScan
	speed_queue = xQueueCreate(1, sizeof(uint8_t)); // Para o controle de velocidade do motor
	lidar_data_queue = xQueueCreate(16, sizeof(lidar_data_recieved_t)); // Dados recebidos do LIDAR a serem processados
	processed_lidar_data_queue = xQueueCreate(16, sizeof(processed_lidar_data_t)); // Dados processados do LIDAR

	ros_semaphore = xSemaphoreCreateMutex();
	// Start micro-ROS task
	TaskHandle_t microros_task_handle = NULL;	
	xTaskCreatePinnedToCore(micro_ros_task, 
				"uros_task", 
				CONFIG_MICRO_ROS_APP_STACK, 
				NULL,
				CONFIG_MICRO_ROS_APP_TASK_PRIO, 
				&microros_task_handle,
				1);
	
	if (microros_task_handle != NULL) {
		ESP_LOGI(TAG_MAIN, "micro-ROS task created");
	}

	#ifdef SIMULATE_LIDAR
		TaskHandle_t simulate_lidar_task_handle = NULL;	
		xTaskCreatePinnedToCore(Simulate_Lidar, 
					"TX_task", 
					CONFIG_MICRO_ROS_APP_STACK, 
					NULL,
					CONFIG_MICRO_ROS_APP_TASK_PRIO, 
					&simulate_lidar_task_handle,
					0);
		
		if (simulate_lidar_task_handle != NULL) {
				ESP_LOGI(TAG_MAIN, "Simulate_Lidar task created");
		}
	#endif
	#ifdef SIMULATE_LIDAR2
		TaskHandle_t simulate_lidar_task_handle = NULL;	
		xTaskCreatePinnedToCore(Simulate_Lidar2, 
					"TX_task", 
					CONFIG_MICRO_ROS_APP_STACK, 
					NULL,
					CONFIG_MICRO_ROS_APP_TASK_PRIO, 
					&simulate_lidar_task_handle,
					tskNO_AFFINITY);
		
		if (simulate_lidar_task_handle != NULL) {
				ESP_LOGI(TAG_MAIN, "Simulate_Lidar task created");
		}
	#endif

	TaskHandle_t recieve_task_handle = NULL;	
	xTaskCreatePinnedToCore(Recieve_LiDAR_Data, 
				"LiDAR_RX_task", 
				CONFIG_MICRO_ROS_APP_STACK, 
				NULL,
				CONFIG_MICRO_ROS_APP_TASK_PRIO+10, 
				&recieve_task_handle,
				tskNO_AFFINITY);

	if (recieve_task_handle != NULL) {
			ESP_LOGI(TAG_MAIN, "Recieve_LiDAR_Data task created");
	}

	TaskHandle_t process_data_task_handle = NULL;	
	xTaskCreatePinnedToCore(process_data, 
				"Process_Data_task", 
				CONFIG_MICRO_ROS_APP_STACK, 
				NULL,
				CONFIG_MICRO_ROS_APP_TASK_PRIO-1, 
				&process_data_task_handle,
				tskNO_AFFINITY);

	if (recieve_task_handle != NULL) {
			ESP_LOGI(TAG_MAIN, "Recieve_LiDAR_Data task created");
	}

	TaskHandle_t process_speed_task_handle = NULL;	
	xTaskCreatePinnedToCore(speed_control, 
				"Process_Data_task", 
				CONFIG_MICRO_ROS_APP_STACK, 
				NULL,
				CONFIG_MICRO_ROS_APP_TASK_PRIO-1, 
				&process_speed_task_handle,
				tskNO_AFFINITY);

	if (process_speed_task_handle != NULL) {
			ESP_LOGI(TAG_MAIN, "Speed_Control task created");
	}

	TaskHandle_t ROS_message_builder_task_handle = NULL;	
	xTaskCreatePinnedToCore(ROS_message_builder, 
				"ROS_Message_Builder_task", 
				CONFIG_MICRO_ROS_APP_STACK, 
				NULL,
				CONFIG_MICRO_ROS_APP_TASK_PRIO-1, 
				&ROS_message_builder_task_handle,
				1);

	if (ROS_message_builder_task_handle != NULL) {
			ESP_LOGI(TAG_MAIN, "ROS_message_builder_task_handle task created");
	}
}