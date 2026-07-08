from . import Can_com
import struct

def float_to_u8_array_le(value: float):
    # <f = 小端 32位浮点
    b = struct.pack("<f", value)
    return list(b)  # [低位, ..., 高位]


class Can_Motor:
    
    def __init__(self):
        self.Can_Device = Can_com.Can_Device()
        self.Can_Device.open_device()
        self.Can_Device.start_device()
    
    def enable_motor(self,CAN_ID):
        data=[0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFC]
        self.Can_Device.data_transmit(frame_id=CAN_ID,data=data)

    def clear_error(self,CAN_ID):
        data=[0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFB]
        self.Can_Device.data_transmit(frame_id=CAN_ID,data=data)

    def disable_motor(self,CAN_ID):
        data=[0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFD]
        self.Can_Device.data_transmit(frame_id=CAN_ID,data=data)
    
    def set_zero(self,CAN_ID):
        data=[0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFE]
        self.Can_Device.data_transmit(frame_id=CAN_ID,data=data)


    def write_param(self,CAN_ID,RID,data):
        if len(data)!=4:
            print("data length must be 4")
            return
        data=[CAN_ID&0xFF,(CAN_ID>>8)&0xFF,0x55,RID,data[0],data[1],data[2],data[3]]
        self.Can_Device.data_transmit(frame_id=0x7FF,data=data)
    
    def storage_param(self,CAN_ID):
        data=[CAN_ID&0xFF,(CAN_ID>>8)&0xFF,0xAA,0x01]
        self.Can_Device.data_transmit_4(frame_id=0x7FF,data=data)

    def switch_mode(self,CAN_ID,mode):
        data=[mode,0x00,0x00,0x00]
        RID=0x0A
        self.write_param(CAN_ID,RID,data)

    def set_pos_speed(self,CAN_ID,pos,speed):
        frame_id=0x100+CAN_ID
        p_des=float_to_u8_array_le(pos)
        v_des=float_to_u8_array_le(speed)
        data=p_des+v_des
        self.Can_Device.data_transmit(frame_id=frame_id,data=data)

    def set_speed(self,CAN_ID,speed):
        frame_id=0x200+CAN_ID
        v_des=float_to_u8_array_le(speed)#rad/s
        self.Can_Device.data_transmit_4(frame_id=frame_id,data=v_des)

    def set_pos_force(self,CAN_ID,pos,speed_limit,current_limit):
        frame_id=0x300+CAN_ID
        p_des=float_to_u8_array_le(pos)#rad
        v_des=[speed_limit & 0xFF, (speed_limit >> 8) & 0xFF]#0.01rad/s
        i_des=[current_limit & 0xFF, (current_limit >> 8) & 0xFF]
        data=p_des+v_des+i_des
        self.Can_Device.data_transmit(frame_id=frame_id,data=data)

    def set_MIT(self,CAN_ID,p_des,v_des,Kp,Kd,T_ff):
        data = [0x00] * 8
        data[0] = (p_des >> 8) & 0xFF
        data[1] = p_des & 0xFF
        data[2] = (v_des >> 4) & 0xFF
        data[3] = ((v_des & 0x0F) << 4) | ((Kp >> 8) & 0x0F)
        data[4] = Kp & 0xFF
        data[5] = (Kd >> 4) & 0xFF
        data[6] = ((Kd & 0x0F) << 4) | ((T_ff >> 8) & 0x0F)
        data[7] = T_ff & 0xFF
        self.Can_Device.data_transmit(frame_id=CAN_ID,data=data)

    def Can_Monitor(self):
        self.Can_Device.start_receive(channels=(0, 1), max_frames=2500, poll_interval=0.01)

    def get_motor_state(self, can_id):
        """获取指定电机的最新反馈状态"""
        return self.Can_Device.get_motor_state(can_id)

    def get_all_motor_states(self):
        """获取所有电机的最新反馈状态"""
        return self.Can_Device.get_all_motor_states()
