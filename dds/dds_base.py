# Copyright (c) 2025, Unitree Robotics Co., Ltd. All Rights Reserved.
# License: Apache License, Version 2.0
from abc import ABC, abstractmethod
from dds.sharedmemorymanager import SharedMemoryManager
from typing import Any
class DDSObject(ABC):
    def __init__(self):
        self.publishing = False
        self.subscribing = False
        self._closed_channels = set()
    
    @abstractmethod
    def dds_publisher(self) -> None:
        pass
    @abstractmethod
    def dds_subscriber(self,msg:Any,datatype:str=None) -> None:
        """Process subscribe data"""
        pass
    @abstractmethod
    def setup_subscriber(): 
        """Process hand command"""
        pass
    @abstractmethod
    def setup_publisher():
        """Process hand command"""
        pass
    def setup_shared_memory(self, input_shm_name: str = None, output_shm_name: str = None, 
                           input_size: int = 4096, output_size: int = 4096,inputshm_flag:bool=True,outputshm_flag:bool=True):
        """Setup shared memory
        
        Args:
            input_shm_name: input shared memory name
            output_shm_name: output shared memory name
            input_size: input shared memory size
            output_size: output shared memory size
        """
        if inputshm_flag:
            if input_shm_name:
                self.input_shm = SharedMemoryManager(input_shm_name, input_size)
                print(f"[{self.node_name}] Input shared memory: {self.input_shm.get_name()}")
            else:
                self.input_shm = SharedMemoryManager(size=input_size)
                print(f"[{self.node_name}] Input shared memory: {self.input_shm.get_name()}")
        if outputshm_flag:
            if output_shm_name:
                self.output_shm = SharedMemoryManager(output_shm_name, output_size)
                print(f"[{self.node_name}] Output shared memory: {self.output_shm.get_name()}")
            else:
                self.output_shm = SharedMemoryManager(size=output_size)
                print(f"[{self.node_name}] Output shared memory: {self.output_shm.get_name()}")
    def stop_communication(self):
        """Stop publishing / subscribing and release the channels and shared memory this object owns."""
        self.publishing = False
        self.subscribing = False
        self.close()

    def close(self):
        """Close the DDS channels and the shared memory this object owns. Idempotent; retries failures.

        The DDS classes name their channels differently (``publisher``, ``left_gripper_cmd_subscriber``, the
        ``publishers`` dict of the hand), so every attribute holding something with a callable ``Close`` is
        closed - including dict / list / tuple members. A channel whose ``Close`` raised stays open for a retry
        on the next call; the remaining channels and the shared memory are still released.
        """
        closed = getattr(self, "_closed_channels", None)
        if closed is None:
            closed = self._closed_channels = set()
        for name, channel in self._channels():
            if name in closed:
                continue
            try:
                channel.Close()
            except Exception as e:
                print(f"[{getattr(self, 'node_name', 'dds')}] error closing {name}: {e}")
            else:
                closed.add(name)
        for attr in ("input_shm", "output_shm"):
            shm = getattr(self, attr, None)
            if shm is None:
                continue
            try:
                shm.close()
            except Exception as e:
                print(f"[{getattr(self, 'node_name', 'dds')}] error closing {attr}: {e}")

    def _channels(self):
        """(name, channel) for every DDS channel of this object, also inside dicts / lists / tuples."""
        for name, value in list(vars(self).items()):
            if callable(getattr(value, "Close", None)):
                yield name, value
            elif isinstance(value, dict):
                for key, item in list(value.items()):
                    if callable(getattr(item, "Close", None)):
                        yield f"{name}[{key}]", item
            elif isinstance(value, (list, tuple)):
                for i, item in enumerate(list(value)):
                    if callable(getattr(item, "Close", None)):
                        yield f"{name}[{i}]", item
