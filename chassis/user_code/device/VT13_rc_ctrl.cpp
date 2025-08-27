// #include "VT13_rc_ctrl.h"
// #include "main.h"
// #include "CRC8_CRC16.h"


// // remote control data
// //ң�������Ʊ���
// VT13_RC_ctrl_t VT13_rc_ctrl;

// /**
//  * @brief          ��ȡң��������ָ��
//  * @param[in]      none
//  * @retval         ң��������ָ��
//  */
// const VT13_RC_ctrl_t *get_VT13_remote_control_point(void)
// {
//     return &VT13_rc_ctrl;
// }

// /**
//  * @brief          ң����Э�����
//  * @param[in]      VT13_buf: ԭ������ָ��
//  * @param[out]     rc_ctrl: ң��������ָ
//  * @retval         none
//  */
// void VT13_to_rc(/*volatile const*/ uint8_t *VT13_buf, VT13_RC_ctrl_t *rc_ctrl)
// {
//     // �������ָ���Ƿ�Ϊ��
//     if (VT13_buf == NULL || rc_ctrl == NULL)
//     {
//         return;
//     }

//     // ���VT13_buf��ǰ�����ֽ��Ƿ�Ϊ�ض�ֵ������֤CRC16У���
// 	if(VT13_buf[0] == 0xa9 && VT13_buf[1] == 0x53 && verify_CRC16_check_sum(VT13_buf, 21)) 
// 	{			
// 	// ��VT13_buf�н���ͨ��0��ֵ
// 		rc_ctrl->rc.ch[0] = (VT13_buf[2] | (VT13_buf[3] << 8)) & 0x07ff;        //!< Channel 0
// 	// ��VT13_buf�н���ͨ��1��ֵ
// 		rc_ctrl->rc.ch[1] = ((VT13_buf[3] >> 3) | (VT13_buf[4] << 5)) & 0x07ff; //!< Channel 1
// 	// ��VT13_buf�н���ͨ��2��ֵ
// 		rc_ctrl->rc.ch[2] = ((VT13_buf[4] >> 6) | (VT13_buf[5] << 2) |          //!< Channel 2
// 													(VT13_buf[6] << 10)) & 0x07ff;
// 	// ��VT13_buf�н���ͨ��3��ֵ
// 		rc_ctrl->rc.ch[3] = ((VT13_buf[6] >> 1) | (VT13_buf[7] << 7)) & 0x07ff; //!< Channel 3
// 	// ��VT13_buf�н���ģʽ���ص�ֵ
// 		rc_ctrl->rc.mode_sw = ((VT13_buf[7] >> 4) & 0x0003); 
// 	// ��VT13_buf�н���ֹͣ��ť��ֵ
// 		rc_ctrl->rc.stop = ((VT13_buf[7] >> 6) & 0x01);
// 	// ��VT13_buf�н�����ť��ֵ
// 		rc_ctrl->rc.left_button = ((VT13_buf[7] >> 7) & 0x01);//fn
// 	// ��VT13_buf�н����Ұ�ť��ֵ
// 		rc_ctrl->rc.right_button = ((VT13_buf[8] >> 0) & 0x01);
// 	// ��VT13_buf�н������ֵ�ֵ
// 		rc_ctrl->rc.wheel = ((VT13_buf[8] >> 1) | (VT13_buf[9] << 7)) & 0x07FF;
// 	// ��VT13_buf�н������������ֵ
// 		rc_ctrl->rc.shutter = (VT13_buf[9] >> 4) & 0x01;//���
		
// 	// ��VT13_buf�н������X���ֵ
// 		rc_ctrl->mouse.x = (VT13_buf[10] | (VT13_buf[11] << 8));
// 	// ��VT13_buf�н������Y���ֵ
// 		rc_ctrl->mouse.y = (VT13_buf[12] | (VT13_buf[13] << 8));
// 	// ��VT13_buf�н������Z���ֵ
// 		rc_ctrl->mouse.z = (VT13_buf[14] | (VT13_buf[15] << 8));
		
// 	// ��VT13_buf�н�����������״̬
// 		rc_ctrl->mouse.press_l = (VT13_buf[16] >> 0) & 0x03;
// 	// ��VT13_buf�н�������Ҽ���״̬
// 		rc_ctrl->mouse.press_r = (VT13_buf[16] >> 2) & 0x03;
// 	// ��VT13_buf�н�������м���״̬
// 		rc_ctrl->mouse.middle = (VT13_buf[16] >> 4) & 0x03;
		
// 	// ��VT13_buf�н�����ֵ
// 		rc_ctrl->key.v = (VT13_buf[17] | (VT13_buf[18] << 8));
		
// 	// ��VT13_buf�н���CRC16У���
// 		rc_ctrl->crc16 = (VT13_buf[19] | (VT13_buf[20] << 8));
		
// 	// �Խ�������ͨ��ֵ�͹���ֵ����ƫ�Ƶ���
// 		rc_ctrl->rc.ch[0] -= RC_CH_VALUE_OFFSET;
// 		rc_ctrl->rc.ch[1] -= RC_CH_VALUE_OFFSET;
// 		rc_ctrl->rc.ch[2] -= RC_CH_VALUE_OFFSET;
// 		rc_ctrl->rc.ch[3] -= RC_CH_VALUE_OFFSET;
// 		rc_ctrl->rc.wheel -= RC_CH_VALUE_OFFSET;
// 	}
   
// }

