from mvvm.control_indices import *

class ArmControl_Model():
    def __init__(self, initCoords=[1.5, 0.0, 2.5, 0.0, 0.0, 0.0]):
        self.coordsParams = initCoords
        self.prevCoordsParams = self.coordsParams.copy()

        self.angleParams = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
        self.prevAngleParams = self.angleParams.copy()

        #self.tcpParams = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
        #self.prevTcpParams = self.tcpParams.copy()

    # --- Coords
    def undoCoords(self, idx):
        self.coordsParams[idx] = self.prevCoordsParams[idx]

    def getCoordsParam(self, idx):
        return self.coordsParams[idx]
    
    def getPrevCoordsParam(self, idx):
        return self.prevCoordsParams[idx]
    
    def setCoordsParam(self, idx, val):
        self.prevCoordsParams = self.coordsParams.copy()
        #self.prevCoordsParams[idx] = self.coordsParams[idx]
        self.coordsParams[idx] = val    

    def incCoordsParam(self, idx):
        self.prevCoordsParams = self.coordsParams.copy()
        #self.prevCoordsParams[idx] = self.coordsParams[idx]
        self.coordsParams[idx] += .05

    def decCoordsParam(self, idx):
        self.prevCoordsParams = self.coordsParams.copy()
        #self.prevCoordsParams[idx] = self.coordsParams[idx]
        self.coordsParams[idx] -= .05

    # --- Angles
    def undoAngles(self, idx):
        self.angleParams[idx] = self.prevAngleParams[idx]

    def getAngleParam(self, idx):
        return self.angleParams[idx]
    
    def getPrevAngleParam(self, idx):
        return self.prevAngleParams[idx]

    def setAngleParam(self, idx, val):
        self.prevAngleParams = self.angleParams.copy()
        #self.prevAngleParams[idx] = self.angleParams[idx]
        self.angleParams[idx] = val

    def incAngleParam(self, idx):
        self.prevAngleParams = self.angleParams.copy()
        #self.prevAngleParams[idx] = self.angleParams[idx]
        self.angleParams[idx] += .05

    def decAngleParam(self, idx):
        self.prevAngleParams = self.angleParams.copy()
        #self.prevAngleParams[idx] = self.angleParams[idx]
        self.angleParams[idx] -= .05