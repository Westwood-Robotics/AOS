#!usr/bin/env python
__author__    = "Westwood Robotics Corporation"
__email__     = "info@westwoodrobotics.io"
__copyright__ = "Copyright 2026 Westwood Robotics Corporation"
__date__      = "February 21, 2025"
__update__    = "October 9, 2026"
__project__   = "AOS"
__version__   = "0.4.0"
__status__    = "Production"

'''
FTSS (FEETECH HD-1910 / HLS) Actuator Manager

'''

from termcolor import cprint
from Setting.Macros.fts_macros import *
from Library.FTS_ACTUATOR.scservo_sdk import *


class FTSActuatorManager():
    def __init__(self, port='/dev/ttyUSB0', baudrate=1000000):
        # serial communication
        self.baudrate = baudrate
        self.port = port

        self.port_handler = None
        self.packet_handler = None

        self.open_port()

        self.sync_write_number = 0
        self.sync_write_blocks = []

        self.sync_read_number = 0
        self.sync_read_blocks = []

        # FTS parameters
        self.enable_status = {'disable': 0, 'enable': 1}
        self.operating_mode = {
            'current-based position': FTS_MODE_POSITION_CURRENT_LIMIT,
            'velocity':               FTS_MODE_VELOCITY,
            'current':                FTS_MODE_CURRENT,
            'pwm':                    FTS_MODE_PWM,
            'position pd':            FTS_MODE_POSITION_PD,
        }
        self.error_status = {'Input Voltage': 0, 'Angle Sensor': 1, 'Overheat': 2, 'Over Current': 3, 'Overload': 5}

    def open_port(self):
        self.port_handler   = PortHandler(self.port)
        self.packet_handler = hls(self.port_handler)
        self.port_handler.setBaudRate(self.baudrate)

    def close_port(self):
        self.port_handler.closePort()

    def decode_error(self, error_code):
        """
        Decode FTS hardware error byte, e.g., decode_error(code)
        return: error names
        """
        msg = ''
        error_num = 0
        for idx in list(self.error_status.values()):
            if error_code >> idx & 1:
                error_num += 1
                if error_num > 1:
                    msg += ' & '
                msg += list(self.error_status.keys())[list(self.error_status.values()).index(idx)]
        if error_num:
            return msg
        else:
            return "No Error!"

    def decode_feedback(self, motor_states):
        """Decode [position | velocity | current] sign-magnitude values."""
        m = np.copy(motor_states)
        m[:] = np.array([self.packet_handler.scs_tohost(mi, 15) for mi in motor_states])
        return m

    def reboot(self, fts_list):
        """
        Reset FTSs (INST_RESET), e.g., reboot([id1, id2])
        """
        for fts in fts_list:
            self.packet_handler.reSet(fts)

    def ping(self, fts_list):
        """
        Ping FTSs, e.g., ping([id1, id2])
        Return: list of (model_number, comm_result, error); model_number is None if undetected
        """
        ping_list = []
        for fts in fts_list:
            model, result, error = self.packet_handler.ping(fts)
            ping_list.append((model if result == COMM_SUCCESS else None, result, error))
        return ping_list

    def scan(self, id_range=None):
        """
        Scan the bus for online FTSs, e.g., scan() or scan(range(1, 11))
        Return: list of (id, model_number)
        """
        if id_range is None:
            id_range = range(1, MAX_ID + 1)  # 1..252

        found = []
        for scs_id in id_range:
            model, result, error = self.packet_handler.ping(scs_id)
            if result == COMM_SUCCESS:
                found.append((scs_id, model))
        return found

    def set_id(self, old_id, new_id):
        """
        Change the ID of one FTS (EPROM write, requires unlock)
        """
        self.packet_handler.unLockEprom(old_id)
        result, error = self.packet_handler.write1ByteTxRx(old_id, HLS_ID, new_id)
        self.packet_handler.LockEprom(new_id)
        return result, error

    def set_baudrate(self, scs_id, baud_index):
        """
        Change the baud rate of one FTS (EPROM write, requires unlock)
        baud_index: 0=1M, 1=500k, 2=250k, 3=128k, 4=115200, 5=76800, 6=57600, 7=38400
        """
        self.packet_handler.unLockEprom(scs_id)
        result, error = self.packet_handler.write1ByteTxRx(scs_id, HLS_BAUD_RATE, baud_index)
        self.packet_handler.LockEprom(scs_id)
        return result, error

    def calibrate_position(self, scs_id, position):
        """Calibrate the current shaft position to ``position``."""
        return self.packet_handler.reOfsCal(scs_id, position)

    def read(self, fts_list, register_list):
        """
        Read multiple registers of multiple FTSs one by one, e.g., read([id1, id2], [[add1, len1], [add2, len2]])
        Return: list of data and list of error, e.g., [[data11, data12], [data21, data22]], [err1, err2]
        """
        address_list = [register[0] for register in register_list]
        length_list  = [register[1] for register in register_list]

        data_list = []
        error_list = []
        for fts in fts_list:
            data = []
            for idx, address in enumerate(address_list):
                if length_list[idx] == 4:
                    fts_data, fts_comm_result, fts_error = self.packet_handler.read4ByteTxRx(fts, address)
                elif length_list[idx] == 2:
                    fts_data, fts_comm_result, fts_error = self.packet_handler.read2ByteTxRx(fts, address)
                else:
                    fts_data, fts_comm_result, fts_error = self.packet_handler.read1ByteTxRx(fts, address)

                if fts_comm_result == COMM_SUCCESS:
                    data.append(fts_data)
                    error = fts_error
                else:
                    data.append(None)
                    error = None
            data_list += [data]
            error_list.append(error)

        return data_list, error_list

    def write(self, fts_list, register_list, data_list):
        """
        Write multiple registers of multiple FTSs one by one, e.g., write([id1, id2], [[add1, len1], [add2, len2]], [[data11, data12], [data21, data22]])
        Return: list of error, e.g., [err1, err2]
        """
        address_list = [register[0] for register in register_list]
        length_list  = [register[1] for register in register_list]

        error_list = []
        for idx, fts in enumerate(fts_list):
            for jdx, address in enumerate(address_list):
                if length_list[jdx] == 4:
                    fts_comm_result, fts_error = self.packet_handler.write4ByteTxRx(fts, address, data_list[idx][jdx])
                elif length_list[jdx] == 2:
                    fts_comm_result, fts_error = self.packet_handler.write2ByteTxRx(fts, address, data_list[idx][jdx])
                else:
                    fts_comm_result, fts_error = self.packet_handler.write1ByteTxRx(fts, address, data_list[idx][jdx])

            if fts_comm_result == COMM_SUCCESS:
                error = fts_error
            else:
                error = None
            error_list.append(error)

        return error_list

    def sync_write_setup(self, fts_list, register_list, start_indirect_id=None):
        """
        Initialize GroupSyncWrite instance for a contiguous register block,
        e.g., sync_write_setup([id1, id2], [[add1, len1], [add2, len2]])
        Return: GroupSyncWrite block
        """
        address_list = [register[0] for register in register_list]
        length_list  = [register[1] for register in register_list]

        group_sync_write = GroupSyncWrite(self.packet_handler, address_list[0], sum(length_list))

        block = {'id':           self.sync_write_number,
                 'fts_list':      fts_list,
                 'address_list': address_list,
                 'length_list':  length_list,
                 'instance':     group_sync_write}
        self.sync_write_blocks.append(block)
        self.sync_write_number += 1

        return block

    def sync_read_setup(self, fts_list, register_list, start_indirect_id=None):
        """
        Initialize GroupSyncRead instance, e.g., sync_read_setup([id1, id2], [[add1, len1], [add2, len2]])
        Return: GroupSyncRead block
        """
        address_list = [register[0] for register in register_list]
        length_list  = [register[1] for register in register_list]

        start_address = min(address_list)
        end_address   = max(address + length for address, length in zip(address_list, length_list))
        data_length   = end_address - start_address

        group_sync_read = GroupSyncRead(self.packet_handler, start_address, data_length)
        for fts in fts_list:
            fts_addparam_result = group_sync_read.addParam(fts)
            if fts_addparam_result is not True:
                cprint("[FTS ID: %03d] groupSyncRead addparam failed" % fts, 'yellow')

        block = {'id':           self.sync_read_number,
                 'fts_list':      fts_list,
                 'address_list': address_list,
                 'length_list':  length_list,
                 'instance':     group_sync_read}
        self.sync_read_blocks.append(block)
        self.sync_read_number += 1

        return block

    def sync_write(self, sync_write_block, data_list):
        """
        GroupSyncWrite data, sync_write(sync_write_block, [[data11, data12], [data21, data22]])
        """
        fts_list          = sync_write_block['fts_list']
        length_list      = sync_write_block['length_list']
        group_sync_write = sync_write_block['instance']

        group_sync_write.clearParam()
        for idx, fts in enumerate(fts_list):
            val = []
            for jdx, data in enumerate(data_list[idx]):
                if length_list[jdx] == 4:
                    val += [self.packet_handler.scs_lobyte(self.packet_handler.scs_loword(data)),
                            self.packet_handler.scs_hibyte(self.packet_handler.scs_loword(data)),
                            self.packet_handler.scs_lobyte(self.packet_handler.scs_hiword(data)),
                            self.packet_handler.scs_hibyte(self.packet_handler.scs_hiword(data))]
                elif length_list[jdx] == 2:
                    val += [self.packet_handler.scs_lobyte(data), self.packet_handler.scs_hibyte(data)]
                else:
                    val += [data]

            fts_addparam_result = group_sync_write.addParam(fts, val)
            if fts_addparam_result is not True:
                cprint("[FTS ID: %03d] groupSyncWrite addparam failed" % fts, 'yellow')

        fts_comm_result = group_sync_write.txPacket()
        if fts_comm_result != COMM_SUCCESS:
            cprint("[SYNC WRITE ID: %02d] " % sync_write_block['id'] + "%s" % self.packet_handler.getTxRxResult(fts_comm_result), 'yellow')

    def sync_read(self, sync_read_block):
        """
        GroupSyncRead data, sync_read(sync_read_block)
        Return: list of data, e.g., [[data11, data12], [data21, data22]]
        """
        fts_list         = sync_read_block['fts_list']
        address_list    = sync_read_block['address_list']
        length_list     = sync_read_block['length_list']
        group_sync_read = sync_read_block['instance']

        fts_comm_result = group_sync_read.txRxPacket()
        if fts_comm_result != COMM_SUCCESS:
            cprint("[SYNC READ ID: %02d] " % sync_read_block['id'] + "%s" % self.packet_handler.getTxRxResult(fts_comm_result), 'yellow')
            return None
        else:
            data_list = [[None] * len(address_list) for _ in range(len(fts_list))]
            for idx, fts in enumerate(fts_list):
                for jdx, address in enumerate(address_list):
                    data_list[idx][jdx] = group_sync_read.getData(fts, address, length_list[jdx])

            return data_list