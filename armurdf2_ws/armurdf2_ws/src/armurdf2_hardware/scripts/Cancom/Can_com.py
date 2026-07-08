from ctypes import *
import threading
import time
import os

VCI_USBCAN2 = 4
STATUS_OK = 1

def uint_to_float(x, min_val, max_val, bits):
    span = max_val - min_val
    data_norm = float(x) / ((1 << bits) - 1)
    return data_norm * span + min_val

def get_motor_limits(can_id):
    if 1 <= can_id <= 3:
        return 12.5, 10.0, 28.0
    if 4 <= can_id <= 7:
        return 12.5, 30.0, 10.0
    return 12.5, 30.0, 10.0
class VCI_INIT_CONFIG(Structure):  
    _fields_ = [("AccCode", c_uint),
                ("AccMask", c_uint),
                ("Reserved", c_uint),
                ("Filter", c_ubyte),
                ("Timing0", c_ubyte),
                ("Timing1", c_ubyte),
                ("Mode", c_ubyte)
                ]  
class VCI_CAN_OBJ(Structure):  
    _fields_ = [("ID", c_uint),
                ("TimeStamp", c_uint),
                ("TimeFlag", c_ubyte),
                ("SendType", c_ubyte),
                ("RemoteFlag", c_ubyte),
                ("ExternFlag", c_ubyte),
                ("DataLen", c_ubyte),
                ("Data", c_ubyte*8),
                ("Reserved", c_ubyte*3)
                ] 

class VCI_CAN_OBJ_4(Structure):
    _fields_ = [("ID", c_uint),
                ("TimeStamp", c_uint),
                ("TimeFlag", c_ubyte),
                ("SendType", c_ubyte),
                ("RemoteFlag", c_ubyte),
                ("ExternFlag", c_ubyte),
                ("DataLen", c_ubyte),
                ("Data", c_ubyte*4),
                ("Reserved", c_ubyte*3)
                ]

class VCI_CAN_OBJ_ARRAY(Structure):
    _fields_ = [("SIZE", c_uint16), ("STRUCT_ARRAY", POINTER(VCI_CAN_OBJ))]

    def __init__(self, num_of_structs):
        self.STRUCT_ARRAY = cast((VCI_CAN_OBJ * num_of_structs)(), POINTER(VCI_CAN_OBJ))
        self.SIZE = num_of_structs
        self.ADDR = self.STRUCT_ARRAY[0]
 
class Can_Device:
    def __init__(self):
        # 获取当前文件所在目录
        current_dir = os.path.dirname(os.path.abspath(__file__))
        so_path = os.path.join(current_dir, 'libcontrolcan.so')

        self.CanDLLName = so_path
        self.canDLL = cdll.LoadLibrary(so_path)
        print(f'Loaded CAN library: {so_path}')
        self._recv_thread = None
        self._recv_stop_event = threading.Event()
        self._recv_buffer = {}  # {CAN_ID: {'q': pos, 'dq': vel, 'tau': torque, 'timestamp': time}}
        self._recv_lock = threading.Lock()

    def open_device(self):
        ret = self.canDLL.VCI_OpenDevice(VCI_USBCAN2, 0, 0)
        if ret == STATUS_OK:
            print('调用 VCI_OpenDevice成功\r\n')
        if ret != STATUS_OK:
            print('调用 VCI_OpenDevice出错\r\n')

    def start_device(self):
        #初始0通道
        vci_initconfig = VCI_INIT_CONFIG(0x80000008, 0xFFFFFFFF, 0,
                                        0, 0x00, 0x14, 0)#波特率125k，正常模式 #1000 Kbps 0x00 0x14
        ret = self.canDLL.VCI_InitCAN(VCI_USBCAN2, 0, 0, byref(vci_initconfig))
        if ret == STATUS_OK:
            print('调用 VCI_InitCAN1成功\r\n')
        if ret != STATUS_OK:
            print('调用 VCI_InitCAN1出错\r\n')
        
        ret = self.canDLL.VCI_StartCAN(VCI_USBCAN2, 0, 0)
        if ret == STATUS_OK:
            print('调用 VCI_StartCAN1成功\r\n')
        if ret != STATUS_OK:
            print('调用 VCI_StartCAN1出错\r\n')
        
        #初始1通道
        ret = self.canDLL.VCI_InitCAN(VCI_USBCAN2, 0, 1, byref(vci_initconfig))
        if ret == STATUS_OK:
            print('调用 VCI_InitCAN2 成功\r\n')
        if ret != STATUS_OK:
            print('调用 VCI_InitCAN2 出错\r\n')
        
        ret = self.canDLL.VCI_StartCAN(VCI_USBCAN2, 0, 1)
        if ret == STATUS_OK:
            print('调用 VCI_StartCAN2 成功\r\n')
        if ret != STATUS_OK:
            print('调用 VCI_StartCAN2 出错\r\n')

    def data_transmit(self,frame_id,data,channel=0,send_type=1, is_remote=0, is_extended=0):
        data_len = len(data)
        if data_len > 8:
            raise ValueError("data length must be <= 8")

        data_array = (c_ubyte * 8)(*data, *([0] * (8 - data_len)))
        reserved = (c_ubyte * 3)(0, 0, 0)
        
        can_obj = VCI_CAN_OBJ(
            frame_id,
            0,              # TimeStamp
            0,              # TimeFlag
            send_type,      # SendType
            is_remote,      # RemoteFlag
            is_extended,    # ExternFlag
            data_len,
            data_array,
            reserved
        )
        print("frame_id=", hex(frame_id), "data=", list(data_array),"len=", data_len)
        ret = self.canDLL.VCI_Transmit(VCI_USBCAN2, 0, channel, byref(can_obj), 1)
        
        return ret == STATUS_OK

    def data_transmit_4(self, frame_id, data, channel=0, send_type=1, is_remote=0, is_extended=0):
        data_len = len(data)
        if data_len > 4:
            raise ValueError("data length must be <= 4")

        data_array = (c_ubyte * 4)(*data, *([0] * (4 - data_len)))
        reserved = (c_ubyte * 3)(0, 0, 0)

        can_obj = VCI_CAN_OBJ_4(
            frame_id,
            0,  # TimeStamp
            0,  # TimeFlag
            send_type,  # SendType
            is_remote,  # RemoteFlag
            is_extended,  # ExternFlag
            data_len,
            data_array,
            reserved
        )
        print("frame_id=", hex(frame_id), "data=", list(data_array), "len=", data_len)
        ret = self.canDLL.VCI_Transmit(VCI_USBCAN2, 0, channel, byref(can_obj), 1)

        return ret == STATUS_OK

    def start_receive(self, channels=(0, 1), max_frames=2500, poll_interval=0.01):
        if self._recv_thread and self._recv_thread.is_alive():
            return False

        self._recv_stop_event.clear()
        rx_vci_can_obj = VCI_CAN_OBJ_ARRAY(max_frames)

        def _recv_loop():
            while not self._recv_stop_event.is_set():
                for channel in channels:
                    ret = self.canDLL.VCI_Receive(
                        VCI_USBCAN2,
                        0,
                        channel,
                        byref(rx_vci_can_obj.ADDR),
                        max_frames,
                        0,
                    )
                    if ret > 0:
                        for i in range(0, ret):
                            print(f"CAN{channel + 1}通道接收成功", end=" ")
                            print("ID：", end="")
                            print(hex(rx_vci_can_obj.STRUCT_ARRAY[i].ID), end=" ")
                            data_len = len(rx_vci_can_obj.STRUCT_ARRAY[i].Data)
                            print("DataLen：", end="")
                            print(hex(data_len), end=" ")
                            print("Data：", end="")
                            print(list(rx_vci_can_obj.STRUCT_ARRAY[i].Data), end=" ")
                            print("\r")
                        
                            can_obj = rx_vci_can_obj.STRUCT_ARRAY[i]
                            CAN_ID = can_obj.Data[0] & 0x0F
                            ERR = can_obj.Data[0] >> 4
                            POS = (can_obj.Data[1] << 8) | can_obj.Data[2]
                            VEL = (can_obj.Data[3] << 4) | (can_obj.Data[4] >> 4)
                            T = ((can_obj.Data[4] & 0x0F) << 8) | can_obj.Data[5]
                            T_MOS = can_obj.Data[6]
                            T_Rotor = can_obj.Data[7]

                            q_max, dq_max, tau_max = get_motor_limits(CAN_ID)
                            recv_q = uint_to_float(POS, -q_max, q_max, 16)
                            recv_dq = uint_to_float(VEL, -dq_max, dq_max, 12)
                            recv_tau = uint_to_float(T, -tau_max, tau_max, 12)

                            with self._recv_lock:
                                self._recv_buffer[CAN_ID] = {
                                    'q': recv_q,
                                    'dq': recv_dq,
                                    'tau': recv_tau,
                                    'err': ERR,
                                    't_mos': T_MOS,
                                    't_rotor': T_Rotor,
                                    'timestamp': time.time()
                                }

                if poll_interval:
                    time.sleep(poll_interval)

        self._recv_thread = threading.Thread(target=_recv_loop, daemon=True)
        self._recv_thread.start()
        return True

    def stop_receive(self, timeout=None):
        if not self._recv_thread:
            return
        self._recv_stop_event.set()
        self._recv_thread.join(timeout=timeout)

    def get_motor_state(self, can_id):
        """获取指定电机的最新状态"""
        with self._recv_lock:
            return self._recv_buffer.get(can_id)

    def get_all_motor_states(self):
        """获取所有电机的最新状态"""
        with self._recv_lock:
            return dict(self._recv_buffer)


