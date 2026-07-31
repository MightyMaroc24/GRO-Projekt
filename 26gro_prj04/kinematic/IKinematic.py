from abc import ABC, abstractmethod

class IKinematic(ABC):

    @abstractmethod
    def get_number_of_joints(self) -> int:
        pass

    @abstractmethod
    def forward_kinematic(self, joint_degrees:list):
        pass

    @abstractmethod
    def inverse_kinematic(self, coords:list):
        pass

    #@abstractmethod
    #def world2tcp(self, coords, angles):
    #    pass
#
    #@abstractmethod
    #def tcp2world(self, coords, angles):
    #    pass
