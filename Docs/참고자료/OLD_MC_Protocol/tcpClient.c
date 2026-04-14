/*
 * tcpClient.c
 *
 *  Created on: 2022. 3. 11.
 *      Author: LAPTOP-044JSH
 */




#include "tcpClient.h"
#include "lwip/opt.h"
#include "lwip/sys.h"
#include "lwip/api.h"
#include "lwip/tcp.h"
#include "lwip/debug.h"
#include "lwip/stats.h"
#include "lwip/tcp.h"
#include "lwip/memp.h"

#include <tcpbase.h>
static struct tcp_pcb *pcb_client; //client pcb
static ip_addr_t server_addr; //server ip

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN Variables */
extern struct netif gnetif; //extern gnetif
osThreadId tcpClientTaskHandle;  //tcp client task handle
//struct time_packet packet; //256 bytes time_packet structure

/* USER CODE END Variables */



//struct time_packet packet; //256 bytes time_packet structure
uint8_t packet[250];
uint8_t writePacket[250]= {0x50,0x00,0x00,0xFF,0xFF,0x03,0x00,0x10,0x00,0x10,0x00,0x01,0x14,0x00,0x00,0xD0,0x07,0x00,0xA8,0x02,0x00,0xD2,0x04};
uint8_t readPacket[21] = {0x50,0x00,0x00,0xFF,0xFF,0x03,0x00,0x0C,0x00,0x10,0x00,0x01,0x04,0x00,0x00,0xD0,0x07,0x00,0xA8,0x64,0x00};

uint8_t tcpTxBuff[250];
uint8_t tcpDataSize;
extern uint8_t flashData[100];
extern uint8_t detectionFlag[2];
extern uint8_t dofoFlag;
extern uint16_t remainValue;
uint16_t nRead = 0; //read buffer index
uint16_t nWritten = 0; //write buffer index

/* callback functions */
static err_t tcp_callback_connected(void *arg, struct tcp_pcb *pcb_new, err_t err);
static err_t tcp_callback_sent(void *arg, struct tcp_pcb *tpcb, u16_t len);
static err_t tcp_callback_received(void *arg, struct tcp_pcb *tpcb, struct pbuf *p, err_t err);
static err_t tcp_callback_poll(void *arg, struct tcp_pcb *tpcb);
static void tcp_callback_error(void *arg, err_t err);

/* functions */
static void app_open_conn(void); //open function
void app_close_conn(void); //close function
static void app_send_data(void); //send function
extern uint8_t FAD_RelayCheck(void);
extern void register_copy(void);
extern uint8_t curButton;
uint8_t TCPstack = 0;
uint8_t tcpFlag = COMMAND_READ;
int16_t OSREGISTER[101];
extern uint8_t relayFlag;
extern uint8_t connectFlag;
//extern float SensorTemp[2];


void Read_MX_Protocol(uint32_t addr , uint16_t num)
{
	{
		tcpDataSize = 21;
		memset(&packet,0,125);

		readPacket[WRITE_ADDR0] = (uint8_t)addr;
		readPacket[WRITE_ADDR1] = (uint8_t)(addr>>8);
		readPacket[WRITE_ADDR2] = (uint8_t)(addr>>16);

		readPacket[WRITE_NUMBEROF0] = (uint8_t)num;
		readPacket[WRITE_NUMBEROF1] = (uint8_t)(num>>8);

		memcpy(&packet, &readPacket, tcpDataSize);

	}
}

void Write_MX_protocol(uint32_t addr, uint16_t num, int16_t data[])
{
	{
		tcpDataSize = 21 + (num * 2);

		memset(&packet,0,125);

		writePacket[READ_ADDR0] = (uint8_t)addr;
		writePacket[READ_ADDR1] = (uint8_t)(addr>>8);
		writePacket[READ_ADDR2] = (uint8_t)(addr>>16);


		writePacket[READ_LENGTH0] = (uint8_t)(0x0C + (num * 2));
		writePacket[READ_LENGTH1] = (uint8_t)((0x0C + (num * 2)) >> 8);

		writePacket[READ_NUMBEROF0] = (uint8_t)num;
		writePacket[READ_NUMBEROF1] = (uint8_t)(num>>8);


		for(uint8_t i = 0 ; i < num; i ++)
		{
			writePacket[READ_DATA0 +(i * 2)] = (uint8_t)(data[i]);
			writePacket[READ_DATA1 +(i * 2)] = (uint8_t)((data[i])>>8);
		}




		memcpy(&packet, &writePacket, tcpDataSize);

	}

}
void app_start_get_time(void)
{

	if(TCPstack == TCP_IDLE)
	{
	  app_open_conn();
	  TCPstack = TCP_CONNECTED;
	}
	else if(TCPstack == TCP_SEND_DATA)
	{
		app_send_data();
		TCPstack = TCP_RECEIVE_DATA;
	}
}

static void app_open_conn(void)
{
  err_t err;

  if (pcb_client == NULL)
  {
    pcb_client = tcp_new();
    if (pcb_client == NULL) //lack of memory
    {
      memp_free(MEMP_TCP_PCB, pcb_client);
      pcb_client = NULL;
    }
  }

  IP4_ADDR(&server_addr, flashData[12], flashData[13], flashData[14], flashData[15]); //server ip
  err = tcp_connect(pcb_client, &server_addr, SERVER_PORT + (20*(flashData[3] - 50)), tcp_callback_connected); //connect
  if(err == ERR_ISCONN) //already connected
  {
   //app_close_conn();
	//app_send_data();
  }
}
static err_t tcp_callback_connected(void *arg, struct tcp_pcb *pcb_new, err_t err)
{
  LWIP_UNUSED_ARG(arg);

  if (err != ERR_OK) //error when connect to the server
  {
    return err;
  }

  tcp_setprio(pcb_new, TCP_PRIO_MAX); //set priority for the client pcb

  tcp_arg(pcb_new, 0); //no argument is used
  tcp_sent(pcb_new, tcp_callback_sent); //register send callback
  tcp_recv(pcb_new, tcp_callback_received);  //register receive callback
  tcp_err(pcb_new, tcp_callback_error); //register error callback
  tcp_poll(pcb_new, tcp_callback_poll, 0); //register poll callback

//  app_send_data(); //send a request
  connectFlag = 1;
  TCPstack = TCP_SEND_DATA;
  return ERR_OK;
}


static void app_send_data(void)
{
  nWritten = 0; //clear index
  uint16_t temp = 0;

  if(tcpFlag == COMMAND_WRITE)  //Write Data
  {
	 if(flashData[3] <60 && flashData[3] >= 50)
	 {

//		 OSREGISTER[97] = curButton;
//
//
//		 if(detectionFlag[0] > 0 || detectionFlag[1] > 0)
//		 {
//
//		 }
//		 OSREGISTER[90] = detectionFlag[0];
//		 OSREGISTER[91] = detectionFlag[1];
//
//		 OSREGISTER[88] = remainValue;

		 temp = 15000 + ((uint16_t)flashData[3] * 200 - 9900);
		 Write_MX_protocol(temp,100,OSREGISTER);
	 }

  }
  else if(tcpFlag == COMMAND_READ) // Read data
  {
		if(flashData[3] <60 && flashData[3] >= 50)
		{
			 temp = 15000 + ((uint16_t)flashData[3] * 200 - 10000);
			 Read_MX_Protocol(temp,100);
		}

  }

  tcp_write(pcb_client, &packet, tcpDataSize, 0); //use pointer, should not changed until receive ACK
  nWritten = 0;
}

static err_t tcp_callback_sent(void *arg, struct tcp_pcb *tpcb, u16_t len)
{
  LWIP_UNUSED_ARG(arg);
  LWIP_UNUSED_ARG(tpcb);
  LWIP_UNUSED_ARG(len);

  nWritten += len;

  if(nWritten < tcpDataSize) //need to flush remain data
  {
    tcp_output(pcb_client); //flush
  }
  else if(nWritten > tcpDataSize) //invalid length of sent data
  {
    app_close_conn();
  }
  else
  {

  }
  return ERR_OK;

}
static err_t tcp_callback_received(void *arg, struct tcp_pcb *tpcb, struct pbuf *p, err_t err)
{
  err_t ret_err;

  if (p == NULL) //pbuf is null when session is closed
  {
    app_close_conn();
    ret_err = ERR_OK;
  }
  else if (err != ERR_OK) //ERR_ABRT is returned when called tcp_abort
  {
    tcp_recved(tpcb, p->tot_len); //advertise window size

    pbuf_free(p); //free pbuf
    ret_err = err;
  }
  else //receiving data
  {
    tcp_recved(tpcb, p->len); //advertise window size
    //memset(&tcpTxBuff,0,200);
    memcpy(&tcpTxBuff, p->payload, p->len);
    nRead = p->len;

    if(nRead == 48)//&& tcpTxBuff.type == RESP) //if received length is valid
    {
      nRead = 0;
      //app_close_conn(); //close connection
     // TCPstack = 0;
    }
    else if(nRead > 48)
    {
      nRead = 0;
     // app_close_conn(); //close connection
    //  TCPstack = 0;
    }

    pbuf_free(p); //free pbuf
    ret_err = ERR_OK;
  }

  if(tcpFlag == COMMAND_READ)
  {
	  memcpy((uint8_t*)OSREGISTER, &tcpTxBuff[11], 200);
	  tcpFlag = COMMAND_WRITE;

//	  OSREGISTER[42] = dofoFlag;//FAD_RelayCheck();//Relay
//	  OSREGISTER[10] = SensorTemp[0] - 250;//Key
//	  OSREGISTER[11] = SensorTemp[1] - 125;//ITV
	  register_copy();

//	  if(OSREGISTER[0] == 0 )
//	  {
//		  relayFlag = 0;
//	  }
//	  else
//	  {
//		  relayFlag = 1;
//	  }
  }
  else if(tcpFlag == COMMAND_WRITE)
  {
	  {
		  tcpFlag = COMMAND_READ;
	  }
  }

 // tcpFlag = COMMAND_WRITE;
  TCPstack = TCP_SEND_DATA;

  return ret_err;
}

void app_close_conn(void)
{
  /* clear callback functions */
  tcp_arg(pcb_client, NULL);
  tcp_sent(pcb_client, NULL);
  tcp_recv(pcb_client, NULL);
  tcp_err(pcb_client, NULL);
  tcp_poll(pcb_client, NULL, 0);

  tcp_close(pcb_client);    //close connection

  TCPstack = TCP_IDLE;
  pcb_client = NULL;
}

/*
 *  error callback
 *  call when there's an error, turn on an error led
 */
static void tcp_callback_error(void *arg, err_t err)
{
  LWIP_UNUSED_ARG(arg);
  LWIP_UNUSED_ARG(err);
}

/*
 * poll callbacks
 * called when lwip is idle, do something such as watchdog reset
 */
static err_t tcp_callback_poll(void *arg, struct tcp_pcb *tpcb)
{
  return ERR_OK;
}


