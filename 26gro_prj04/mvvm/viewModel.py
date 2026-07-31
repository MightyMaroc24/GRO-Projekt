from PyQt5.QtCore import QObject, pyqtSignal
from mvvm.robot_config import *
from mvvm.model import ArmControl_Model
from mvvm.control_indices import *

class ArmControl_ViewModel(QObject):
    coordsParamChanged = pyqtSignal(int)
    angleParamChanged = pyqtSignal(int)

    def __init__(self, model:ArmControl_Model): #, mode=Mode.COORDS):
        super().__init__()
        self._model = model

    def reset_joints(self):
        self._model.angleParams = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
        self.angleParamChanged.emit(JointControlIdx.joint1)
        self.angleParamChanged.emit(JointControlIdx.joint2)
        self.angleParamChanged.emit(JointControlIdx.joint3)
        self.angleParamChanged.emit(JointControlIdx.joint4)
        self.angleParamChanged.emit(JointControlIdx.joint5)
        self.angleParamChanged.emit(JointControlIdx.joint6)

    def undoCoords(self, idx):
        self._model.undoCoords(idx)

    def undoAngles(self, idx):
        self._model.undoAngles(idx)

    def getCoordsParam(self, idx:CartesianControlIdx):
        return self._model.getCoordsParam(idx)
    
    def getAllCoordParams(self):
        x = self._model.getCoordsParam(CartesianControlIdx.x)
        y = self._model.getCoordsParam(CartesianControlIdx.y)
        z = self._model.getCoordsParam(CartesianControlIdx.z)
        roll = self._model.getCoordsParam(CartesianControlIdx.roll)
        pitch = self._model.getCoordsParam(CartesianControlIdx.pitch)
        yaw = self._model.getCoordsParam(CartesianControlIdx.yaw)
        return [x,y,z,roll,pitch,yaw]

    def getPrevCoordsParam(self, idx:CartesianControlIdx):
        return self._model.getPrevCoordsParam(idx)
    
    def getAllPrevCoordParams(self):
        x = self._model.getPrevCoordsParam(CartesianControlIdx.x)
        y = self._model.getPrevCoordsParam(CartesianControlIdx.y)
        z = self._model.getPrevCoordsParam(CartesianControlIdx.z)
        roll = self._model.getPrevCoordsParam(CartesianControlIdx.roll)
        pitch = self._model.getPrevCoordsParam(CartesianControlIdx.pitch)
        yaw = self._model.getPrevCoordsParam(CartesianControlIdx.yaw)
        return [x,y,z,roll,pitch,yaw]

    def setCoordsParam(self, idx:CartesianControlIdx, val):
        self._model.setCoordsParam(idx, val)

    def getAngleParam(self, idx:JointControlIdx):
        return self._model.getAngleParam(idx)
    
    def getAllAngleParams(self):
        d1 = self._model.getAngleParam(JointControlIdx.joint1)
        d2 = self._model.getAngleParam(JointControlIdx.joint2)
        d3 = self._model.getAngleParam(JointControlIdx.joint3)
        d4 = self._model.getAngleParam(JointControlIdx.joint4)
        d5 = self._model.getAngleParam(JointControlIdx.joint5)
        d6 = self._model.getAngleParam(JointControlIdx.joint6)
        return [d1, d2, d3, d4, d5, d6]

    def getPrevAngleParam(self, idx:JointControlIdx):
        return self._model.getPrevAngleParam(idx)

    def getAllPrevAngleParams(self):
        d1 = self._model.getPrevAngleParam(JointControlIdx.joint1)
        d2 = self._model.getPrevAngleParam(JointControlIdx.joint2)
        d3 = self._model.getPrevAngleParam(JointControlIdx.joint3)
        d4 = self._model.getPrevAngleParam(JointControlIdx.joint4)
        d5 = self._model.getPrevAngleParam(JointControlIdx.joint5)
        d6 = self._model.getPrevAngleParam(JointControlIdx.joint6)
        return [d1, d2, d3, d4, d5, d6]

    def setAngleParam(self, idx:JointControlIdx, val):
        self._model.setAngleParam(idx, val)

    def incCoordsParam(self, idx:CartesianControlIdx):
        if self._model.getCoordsParam(idx) < CoordsUpperLimit[idx]:
            self._model.incCoordsParam(idx)
            if self._model.getCoordsParam(idx) > CoordsUpperLimit[idx]:
                self._model.setCoordsParam(idx, CoordsUpperLimit[idx])
            self.coordsParamChanged.emit(idx)

    def decCoordsParam(self, idx:CartesianControlIdx):
        if self._model.getCoordsParam(idx) > CoordsLowerLimit[idx]:
            self._model.decCoordsParam(idx)
            if self._model.getCoordsParam(idx) < CoordsLowerLimit[idx]:
                self._model.setCoordsParam(idx, CoordsLowerLimit[idx])
            self.coordsParamChanged.emit(idx)

    def incAngleParam(self, idx:JointControlIdx):
        if self._model.getAngleParam(idx) < AnglesUpperLimitRadians[idx]:
            self._model.incAngleParam(idx)
            if self._model.getAngleParam(idx) > AnglesUpperLimitRadians[idx]:
                self._model.setAngleParam(idx, AnglesUpperLimitRadians[idx])
            self.angleParamChanged.emit(idx)

    def decAngleParam(self, idx:JointControlIdx):
        if self._model.getAngleParam(idx) > AnglesLowerLimitRadians[idx]:
            self._model.decAngleParam(idx)
            if self._model.getAngleParam(idx) < AnglesLowerLimitRadians[idx]:
                self._model.setAngleParam(idx, AnglesLowerLimitRadians[idx])
            self.angleParamChanged.emit(idx)