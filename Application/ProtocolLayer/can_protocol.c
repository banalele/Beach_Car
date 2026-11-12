#include "can_protocol.h"
#include "motor.h"



/**
 *  @brief  CAN1 ��������
 */
void CAN1_rxDataHandler(uint32_t rxId, uint8_t *rxBuf)
{
	switch (rxId)
	{
		case ID_WHEEL_L:
			Motor[WHEEL_L].rx(&Motor[WHEEL_L],rxBuf);
			break;
		
		case ID_WHEEL_R:
			Motor[WHEEL_R].rx(&Motor[WHEEL_R],rxBuf);
			break;
		
		case ID_SCREEN_L:
			Motor[SCREEN_L].rx(&Motor[SCREEN_L],rxBuf);
			break;
		
		case ID_SCREEN_R:
			Motor[SCREEN_R].rx(&Motor[SCREEN_R],rxBuf);
			break;
		
		case ID_BUCKET:
			Motor[BUCKET].rx(&Motor[BUCKET],rxBuf);
			break;
	}
}



/**
 *  @brief  CAN2
 */
void CAN2_rxDataHandler(uint32_t rxId, uint8_t *rxBuf)
{
	switch (rxId)
	{
		case 0x001:
		
		break;
		default:
			break;
	}
}


/**
 *  @brief  CAN3 ��������
 */
void CAN3_rxDataHandler(uint32_t rxId, uint8_t *rxBuf)
{
	switch (rxId)
	{
		default:
			break;
	}
}
