import math, pytest
from px4_vla_bridge.validation import finite_float, positive_float
from px4_vla_bridge.waypoint import WaypointTarget, horizontal_distance_m
from px4_vla_bridge.phase1_state import StabilityGate

@pytest.mark.parametrize('bad',[True,False,math.nan,math.inf,'x',None])
def test_finite_rejects(bad):
    with pytest.raises(ValueError): finite_float(bad,'v')
def test_positive():
    assert positive_float(2,'v')==2.0
    with pytest.raises(ValueError): positive_float(0,'v')
def test_waypoint_validates():
    with pytest.raises(ValueError): WaypointTarget(math.nan,0,0,0)
    assert WaypointTarget(1,2,3,0).x==1.0
def test_distance_rejects_nan():
    with pytest.raises(ValueError): horizontal_distance_m(current_x=math.nan,current_y=0,target_x=1,target_y=1)
@pytest.mark.parametrize('bad',[True,1.5,0,-1])
def test_stability_gate_cycles(bad):
    with pytest.raises(ValueError): StabilityGate(bad)
