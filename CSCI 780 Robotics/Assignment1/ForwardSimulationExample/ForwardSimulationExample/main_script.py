import opensim as osim
import sys

model_filename = 'gait9dof18musc_Thelen_BigSpheres_20160914.osim'

model = osim.Model(model_filename)

state = model.initSystem()
model.setUseVisualizer(True)

# Degree based on manual adjustment in OpenSim
# Degree covert to radian source https://www.rapidtables.com/convert/number/degrees-to-radians.html
init_state = [-0.4962145596, 2.0, 0.631, 1.396263, -1.745329, 0.872665, 1.396263, -1.745329, 0.872665, 0.0]

editableCoordSet = model.updCoordinateSet();

for i in range(0,editableCoordSet.getSize()):
    editableCoordSet.get(i).setValue(state, init_state[i])

manager = osim.Manager(model)
finalTime = 5
manager.initialize(state)
manager.integrate(finalTime)

statesDegrees = manager.getStateStorage()
states_table = manager.getStatesTable()

print("Column labels:", states_table.getColumnLabels())
osim.STOFileAdapter.write(states_table, "forwardSimulation.sto")
