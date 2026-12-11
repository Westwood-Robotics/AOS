#!usr/bin/env python
__author__    = "Westwoodrobotics"
__email__     = "info@westwoodrobotics.io"
__copyright__ = "Copyright 2026 Westwood Robotics Corporation"
__date__      = "April 9, 2025"
__update__    = "Sep 12, 2026"
__project__   = "AOS"
__version__   = "0.4.0"
__status__    = "Production"

'''
Pre-generate the shared memory segments in advance
'''

import numpy as np
from Library.SHARED_MEMORY import Manager as shared_memory_manager

class NavigationSharedMemoryManager(shared_memory_manager.SharedMemoryManager):
    """Reject incompatible layouts before a navigation callback can overwrite them."""

    def connect_segment(self):
        super().connect_segment()
        self._check_mapping_size()

    def _check_mapping_size(self):
        if self.mem_addr is None:
            return
        actual = len(self.mem_addr)
        if actual != self.mem_size:
            raise RuntimeError(
                f'{self.robot_name}_{self.seg_name}_mem layout mismatch: '
                f'expected {self.mem_size} bytes, found {actual} bytes. '
                'navigation_status must contain [request_id, status]. '
                'Stop all processes using navigation shared memory, deploy the '
                'same Play/Navigation/memory_manager.py to all of them, run '
                '`python3 -m Play.Navigation.memory_manager` from the THEMIS '
                'project root to recreate it, then restart those processes. '
                'Do not recreate the segment while old readers/writers are running.')

    def set(self, val=None, opt='update'):
        self._check_mapping_size()
        if val is not None:
            for block in self.blocks:
                name = block['name']
                if name in val:
                    shape = np.asarray(val[name]).shape
                    if shape != block['shape']:
                        raise ValueError(
                            f'{self.seg_name}.{name}: expected shape '
                            f"{block['shape']}, got {shape}. "
                            'Update the writer to use the current shared-memory layout.')
        # Multiple processes write disjoint fields. Preserve the latest shared
        # values, not this process's cached mode/status from a previous get().
        return super().set(val, opt)


# Navigation Command
NAVIGATION_COMMAND = NavigationSharedMemoryManager(robot_name='THEMIS', seg_name='NAVIGATION_COMMAND', init=False)
NAVIGATION_COMMAND.add_block(name='horizontal_velocity',     data=np.zeros(2))
NAVIGATION_COMMAND.add_block(name='horizontal_velocity_apf', data=np.zeros(2))
NAVIGATION_COMMAND.add_block(name='yaw_rate',                data=np.zeros(1))
NAVIGATION_COMMAND.add_block(name='in_avaliable_region',     data=np.zeros(1))
NAVIGATION_COMMAND.add_block(name='navigation_mode',         data=np.zeros(1))
# [request_id, status]: 0 waiting, 1 accepted, 2 executing, 3 canceling,
# 4 succeeded, 5 canceled, 6 aborted/submission failed. ID 0 means no request.
# Positive IDs come from /autonomous_navigation_goal; negative IDs are internal.
NAVIGATION_COMMAND.add_block(name='navigation_status',       data=np.zeros(2, dtype=np.int64))
NAVIGATION_COMMAND.add_block(name='global_yaw',              data=np.zeros(1))



MEMORY_SEGMENT_LIST = [NAVIGATION_COMMAND]


def init():
    """
    Initialize if main
    """
    NAVIGATION_COMMAND.initialize = True


def connect():
    """
    Connect and create segment
    """
    NAVIGATION_COMMAND.connect_segment()


if __name__ == '__main__':
    init()
    connect()
else:
    connect()
