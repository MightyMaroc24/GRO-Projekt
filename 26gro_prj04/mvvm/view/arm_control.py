
from PyQt5 import QtWidgets, QtGui, QtCore
from mvvm.control_indices import *

class ArmControlView(QtWidgets.QTabWidget):
    def __init__(self, mainWindow, viewModel):
        super().__init__()
        self ._viewModel = viewModel
        self._mainWindow = mainWindow

    def setup(self):
        self._setupParameterButtons(self._mainWindow)
        self._setupParameterValues(self._mainWindow)
        self._setViewModelDataBinding()

    def retranslate(self, translate):
        self.xLabel.setText(translate("ArmControl", "x"))
        self.yLabel.setText(translate("ArmControl", "y"))
        self.zLabel.setText(translate("ArmControl", "z"))
        self.rollLabel.setText(translate("ArmControl", "Rot-x"))
        self.pitchLabel.setText(translate("ArmControl", "Rot-y"))
        self.yawLabel.setText(translate("ArmControl", "Rot-z"))
        self.joint1Label.setText(translate("ArmControl", "j1"))
        self.joint2Label.setText(translate("ArmControl", "j2"))
        self.joint3Label.setText(translate("ArmControl", "j3"))
        self.joint4Label.setText(translate("ArmControl", "j4"))
        self.joint5Label.setText(translate("ArmControl", "j5"))
        self.joint6Label.setText(translate("ArmControl", "j6"))
    
        self.xVal.setText(translate("ArmControl", f"{self._viewModel.getCoordsParam(CartesianControlIdx.x)}"))
        self.yVal.setText(translate("ArmControl", f"{self._viewModel.getCoordsParam(CartesianControlIdx.y)}"))
        self.zVal.setText(translate("ArmControl", f"{self._viewModel.getCoordsParam(CartesianControlIdx.z)}"))
        self.rollVal.setText(translate("ArmControl", f"{self._viewModel.getCoordsParam(CartesianControlIdx.roll)}"))
        self.pitchVal.setText(translate("ArmControl", f"{self._viewModel.getCoordsParam(CartesianControlIdx.pitch)}"))
        self.yawVal.setText(translate("ArmControl", f"{self._viewModel.getCoordsParam(CartesianControlIdx.yaw)}"))
        self.joint1Val.setText(translate("ArmControl", f"{self._viewModel.getAngleParam(JointControlIdx.joint1)}"))
        self.joint2Val.setText(translate("ArmControl", f"{self._viewModel.getAngleParam(JointControlIdx.joint2)}"))
        self.joint3Val.setText(translate("ArmControl", f"{self._viewModel.getAngleParam(JointControlIdx.joint3)}"))
        self.joint4Val.setText(translate("ArmControl", f"{self._viewModel.getAngleParam(JointControlIdx.joint4)}"))
        self.joint5Val.setText(translate("ArmControl", f"{self._viewModel.getAngleParam(JointControlIdx.joint5)}"))
        self.joint6Val.setText(translate("ArmControl", f"{self._viewModel.getAngleParam(JointControlIdx.joint6)}"))

    def createParameterLabel(self, ArmControl, font, xPos, yPos, name):
        label = QtWidgets.QLabel(ArmControl)
        label.setGeometry(QtCore.QRect(xPos, yPos, 81, 41))
        label.setFont(font)
        label.setAutoFillBackground(False)
        label.setStyleSheet("background-color: rgb(200, 200, 255)")
        label.setFrameShape(QtWidgets.QFrame.Panel)
        label.setFrameShadow(QtWidgets.QFrame.Raised)
        label.setLineWidth(1)
        label.setMidLineWidth(0)
        label.setAlignment(QtCore.Qt.AlignCenter)
        label.setWordWrap(False)
        label.setObjectName(name)
        return label
        
    def setupParameterLabels(self, window, font_12):
        space_y = 50
        base_y = 250
        current_y = base_y
        self.xLabel     = self.createParameterLabel(window, font_12, 80, current_y, "xLabel")
        current_y += space_y
        self.yLabel     = self.createParameterLabel(window, font_12, 80, current_y, "yLabel")
        current_y += space_y
        self.zLabel     = self.createParameterLabel(window, font_12, 80, current_y, "zLabel")
        current_y += space_y
        self.rollLabel  = self.createParameterLabel(window, font_12, 80, current_y, "rollLabel")
        current_y += space_y
        self.pitchLabel = self.createParameterLabel(window, font_12, 80, current_y, "pitchLabel")
        current_y += space_y
        self.yawLabel   = self.createParameterLabel(window, font_12, 80, current_y, "yawLabel")

        current_y = base_y 
        self.joint1Label = self.createParameterLabel(window, font_12, 80+482, current_y, "joint1Label")
        current_y += space_y
        self.joint2Label = self.createParameterLabel(window, font_12, 80+482, current_y, "joint2Label")
        current_y += space_y
        self.joint3Label = self.createParameterLabel(window, font_12, 80+482, current_y, "joint3Label")
        current_y += space_y
        self.joint4Label = self.createParameterLabel(window, font_12, 80+482, current_y, "joint4Label")
        current_y += space_y
        self.joint5Label = self.createParameterLabel(window, font_12, 80+482, current_y, "joint5Label")
        current_y += space_y
        self.joint6Label = self.createParameterLabel(window, font_12, 80+482, current_y, "joint6Label")
    
    def createParameterButton(self, ArmControl, font, icon, xPos, yPos, name):
        button = QtWidgets.QPushButton(ArmControl)
        button.setGeometry(QtCore.QRect(xPos, yPos, 41, 41))
        button.setFont(font)
        button.setStyleSheet("color : rgb(255, 255, 255);\n""")
        button.setText("")
        button.setIcon(icon)
        button.setIconSize(QtCore.QSize(32, 32))
        button.setFlat(True)
        button.setObjectName(name)
        return button
        
    def _setupParameterButtons(self, ArmControl):
        font_16 = QtGui.QFont()
        font_16.setFamily("Roboto Slab")
        font_16.setPointSize(16)
        icon1 = QtGui.QIcon()
        icon1.addPixmap(QtGui.QPixmap(":/images/up.png"), QtGui.QIcon.Normal, QtGui.QIcon.Off)
        icon2 = QtGui.QIcon()
        icon2.addPixmap(QtGui.QPixmap(":/images/down.png"), QtGui.QIcon.Normal, QtGui.QIcon.Off)

        space_y = 50
        base_y = 250
        current_y = base_y
        self.xDown      = self.createParameterButton(ArmControl, font_16, icon2, 200, current_y, "xDown")
        current_y += space_y
        self.yDown      = self.createParameterButton(ArmControl, font_16, icon2, 200, current_y, "yDown")
        current_y += space_y
        self.zDown      = self.createParameterButton(ArmControl, font_16, icon2, 200, current_y, "zDown")
        current_y += space_y
        self.rollDown   = self.createParameterButton(ArmControl, font_16, icon2, 200, current_y, "rollDown")
        current_y += space_y
        self.pitchDown  = self.createParameterButton(ArmControl, font_16, icon2, 200, current_y, "pitchDown")
        current_y += space_y
        self.yawDown    = self.createParameterButton(ArmControl, font_16, icon2, 200, current_y, "yawDown")
 
        current_y = base_y
        self.xUp        = self.createParameterButton(ArmControl, font_16, icon1, 360, current_y, "xUp")
        current_y += space_y
        self.yUp        = self.createParameterButton(ArmControl, font_16, icon1, 360, current_y, "yUp")
        current_y += space_y
        self.zUp        = self.createParameterButton(ArmControl, font_16, icon1, 360, current_y, "zUp")
        current_y += space_y
        self.rollUp     = self.createParameterButton(ArmControl, font_16, icon1, 360, current_y, "rollUp")
        current_y += space_y
        self.pitchUp    = self.createParameterButton(ArmControl, font_16, icon1, 360, current_y, "pitchUp")
        current_y += space_y
        self.yawUp      = self.createParameterButton(ArmControl, font_16, icon1, 360, current_y, "yawUp")

        current_y = base_y
        self.joint1Down = self.createParameterButton(ArmControl, font_16, icon2, 200+482, current_y, "joint1Down")
        current_y += space_y
        self.joint2Down = self.createParameterButton(ArmControl, font_16, icon2, 200+482, current_y, "joint2Down")
        current_y += space_y
        self.joint3Down = self.createParameterButton(ArmControl, font_16, icon2, 200+482, current_y, "joint3Down")
        current_y += space_y
        self.joint4Down = self.createParameterButton(ArmControl, font_16, icon2, 200+482, current_y, "joint4Down")
        current_y += space_y
        self.joint5Down = self.createParameterButton(ArmControl, font_16, icon2, 200+482, current_y, "joint5Down")
        current_y += space_y
        self.joint6Down = self.createParameterButton(ArmControl, font_16, icon2, 200+482, current_y, "joint6Down")

        current_y = base_y
        self.joint1Up = self.createParameterButton(ArmControl, font_16, icon1, 360+482, current_y, "joint1Up")
        current_y += space_y
        self.joint2Up = self.createParameterButton(ArmControl, font_16, icon1, 360+482, current_y, "joint2Up")
        current_y += space_y
        self.joint3Up = self.createParameterButton(ArmControl, font_16, icon1, 360+482, current_y, "joint3Up")
        current_y += space_y
        self.joint4Up = self.createParameterButton(ArmControl, font_16, icon1, 360+482, current_y, "joint4Up")
        current_y += space_y
        self.joint5Up = self.createParameterButton(ArmControl, font_16, icon1, 360+482, current_y, "joint5Up")
        current_y += space_y
        self.joint6Up = self.createParameterButton(ArmControl, font_16, icon1, 360+482, current_y, "joint6Up")
    
    def createParameterValue(self, ArmControl, font, xPos, yPos, name):
        val = QtWidgets.QLabel(ArmControl)
        val.setGeometry(QtCore.QRect(xPos, yPos, 81, 41))
        val.setFont(font)
        val.setFrameShape(QtWidgets.QFrame.Box)
        val.setFrameShadow(QtWidgets.QFrame.Raised)
        val.setLineWidth(1)
        val.setMidLineWidth(0)
        val.setAlignment(QtCore.Qt.AlignCenter)
        val.setWordWrap(False)
        val.setObjectName(name)
        return val
    
    def _setupParameterValues(self, ArmControl):
        font_14 = QtGui.QFont()
        font_14.setFamily("Roboto Slab")
        font_14.setPointSize(14)
        space_y = 50
        base_y = 250
        current_y = base_y
        self.xVal = self.createParameterValue(ArmControl, font_14, 260, current_y, "xVal")
        current_y += space_y
        self.yVal = self.createParameterValue(ArmControl, font_14, 260, current_y, "yVal")
        current_y += space_y
        self.zVal = self.createParameterValue(ArmControl, font_14, 260, current_y, "zVal")
        current_y += space_y
        self.rollVal = self.createParameterValue(ArmControl, font_14, 260, current_y, "rollVal")
        current_y += space_y
        self.pitchVal = self.createParameterValue(ArmControl, font_14, 260, current_y, "pitchVal")
        current_y += space_y
        self.yawVal = self.createParameterValue(ArmControl, font_14, 260, current_y, "yawVal")
        current_y += space_y
        self.coordsVal = [self.xVal, self.yVal, self.zVal, self.rollVal, self.pitchVal, self.yawVal]
    
        current_y = base_y

        self.joint1Val = self.createParameterValue(ArmControl, font_14, 260+482,current_y , "joint1Val")
        current_y += space_y
        self.joint2Val = self.createParameterValue(ArmControl, font_14, 260+482,current_y , "joint2Val")
        current_y += space_y
        self.joint3Val = self.createParameterValue(ArmControl, font_14, 260+482,current_y , "joint3Val")
        current_y += space_y
        self.joint4Val = self.createParameterValue(ArmControl, font_14, 260+482,current_y , "joint4Val")
        current_y += space_y
        self.joint5Val = self.createParameterValue(ArmControl, font_14, 260+482,current_y , "joint5Val")
        current_y += space_y
        self.joint6Val = self.createParameterValue(ArmControl, font_14, 260+482,current_y , "joint6Val")
        self.jointsVal = [self.joint1Val, self.joint2Val, self.joint3Val, self.joint4Val, self.joint5Val, self.joint6Val]

    def _setViewModelDataBinding(self):
        self.xDown.clicked.connect(lambda: self._viewModel.decCoordsParam(CartesianControlIdx.x))
        self.xUp.clicked.connect(lambda: self._viewModel.incCoordsParam(CartesianControlIdx.x))
        self.yDown.clicked.connect(lambda: self._viewModel.decCoordsParam(CartesianControlIdx.y))
        self.yUp.clicked.connect(lambda: self._viewModel.incCoordsParam(CartesianControlIdx.y))
        self.zDown.clicked.connect(lambda: self._viewModel.decCoordsParam(CartesianControlIdx.z))
        self.zUp.clicked.connect(lambda: self._viewModel.incCoordsParam(CartesianControlIdx.z))
        self.rollDown.clicked.connect(lambda: self._viewModel.decCoordsParam(CartesianControlIdx.roll))
        self.rollUp.clicked.connect(lambda: self._viewModel.incCoordsParam(CartesianControlIdx.roll))
        self.pitchDown.clicked.connect(lambda: self._viewModel.decCoordsParam(CartesianControlIdx.pitch))
        self.pitchUp.clicked.connect(lambda: self._viewModel.incCoordsParam(CartesianControlIdx.pitch))
        self.yawDown.clicked.connect(lambda: self._viewModel.decCoordsParam(CartesianControlIdx.yaw))
        self.yawUp.clicked.connect(lambda: self._viewModel.incCoordsParam(CartesianControlIdx.yaw))

        self.joint1Down.clicked.connect(lambda: self._viewModel.decAngleParam(JointControlIdx.joint1))
        self.joint1Up.clicked.connect(lambda: self._viewModel.incAngleParam(JointControlIdx.joint1))
        self.joint2Down.clicked.connect(lambda: self._viewModel.decAngleParam(JointControlIdx.joint2))
        self.joint2Up.clicked.connect(lambda: self._viewModel.incAngleParam(JointControlIdx.joint2))
        self.joint3Down.clicked.connect(lambda: self._viewModel.decAngleParam(JointControlIdx.joint3))
        self.joint3Up.clicked.connect(lambda: self._viewModel.incAngleParam(JointControlIdx.joint3))
        self.joint4Down.clicked.connect(lambda: self._viewModel.decAngleParam(JointControlIdx.joint4))
        self.joint4Up.clicked.connect(lambda: self._viewModel.incAngleParam(JointControlIdx.joint4))
        self.joint5Down.clicked.connect(lambda: self._viewModel.decAngleParam(JointControlIdx.joint5))
        self.joint5Up.clicked.connect(lambda: self._viewModel.incAngleParam(JointControlIdx.joint5))
        self.joint6Down.clicked.connect(lambda: self._viewModel.decAngleParam(JointControlIdx.joint6))
        self.joint6Up.clicked.connect(lambda: self._viewModel.incAngleParam(JointControlIdx.joint6))