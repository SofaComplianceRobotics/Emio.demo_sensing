def createScene(rootnode):
    from emio.utils.header import addHeader, addSolvers
    from emio.parts.gripper import Gripper
    from emio.parts.controllers.assemblycontroller import AssemblyController
    from emio import Emio
    import Sofa.ImGui as MyGui

    settings, modelling, simulation = addHeader(rootnode, inverse=True)
    addSolvers(simulation)

    rootnode.dt = 0.03
    rootnode.gravity = [0., -9810., 0.]
    rootnode.VisualStyle.displayFlags.value = ["hideBehavior", "hideWireframe"]

    # Add Emio to the scene
    emio = Emio(name="Emio",
                legsName=["longleg"],
                legsModel=["beam"],
                legsPositionOnMotor=["counterclockwisedown", "clockwisedown", "counterclockwisedown", "clockwisedown"],
                centerPartName="whitepart",
                centerPartType="deformable",
                centerPartModel="beam",
                centerPartClass=Gripper,
                extended=True)
    if not emio.isValid():
        return

    simulation.addChild(emio)
    emio.attachCenterPartToLegs()
    emio.addObject(AssemblyController(emio))

    # Add effector
    emio.effector.addObject("MechanicalObject", template="Rigid3", position=[0, 0, 0, 0, 0, 0, 1] * 4)
    emio.effector.addObject("RigidMapping", rigidIndexPerPoint=[0, 1, 2, 3])

    # Target
    effectorTarget = modelling.addChild('Target')
    effectorTarget.addObject('EulerImplicitSolver', firstOrder=True)
    effectorTarget.addObject('CGLinearSolver', iterations=50, tolerance=1e-10, threshold=1e-10)
    effectorTarget.addObject('MechanicalObject', template='Rigid3',
                             position=[0, -170, 0, 0, 0, 0, 1],
                             showObject=True, showObjectScale=20)

    # Add inverse components and GUI
    emio.addInverseComponentAndGUI(effectorTarget.getMechanicalState().position.linkpath, barycentric=True)
    emio.effector.EffectorCoord.maxSpeed.value = 20  # mm/s
    MyGui.clearTCPTargets()
    MyGui.addTCPTarget(label="TCP Target", 
                        constraint=emio.effector.EffectorCoord, 
                        min=-100, max=100,
                        minRotation=emio.motors[0].JointActuator.minAngle.value, 
                        maxRotation=emio.motors[0].JointActuator.maxAngle.value)

    # GUI slider for the gripper opening
    minOpening = 8
    maxOpening = 70
    distanceData = emio.centerpart.Effector.Distance.DistanceMapping.restLengths
    MyGui.addAccessoryFeature(accessoryLabel="Gripper", 
                              featureLabel="Opening", 
                              data=distanceData, 
                              min=minOpening, max=maxOpening)
    MyGui.ProgramWindow.addGripper(data=distanceData, 
                                    minClosingDistance=minOpening, maxClosingDistance=maxOpening)
    MyGui.IOWindow.Output.addData(label="TCP/Frame", data=emio.effector.EffectorCoord.barycenter)

    # Components for the connection to the real robot 
    emio.addConnectionComponents()
        
    return rootnode
