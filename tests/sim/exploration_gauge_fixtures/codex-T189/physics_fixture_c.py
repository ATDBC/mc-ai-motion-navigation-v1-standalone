"""T187c simulator-only completion of the existing floor halo's empty truth.

This touches the calculator's TEST_ORACLE world only. The actor receives exactly
NativeVisionBackend.sense() results from the unchanged scene/cache geometry.
"""
from pathlib import Path
import sys
ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT))

from mc2p.motion_nav.physics_adapter import PhysicsWorldView
from mc2p.motion_nav.physics_types import JAVA_1_21_RULESET
from mc2p.motion_nav.world_model import CellKnowledge, ObservationStamp


def complete_truth_halo(backend):
    """Call after NativeVisionBackend._build_truth(); return fixture metadata."""
    scene=backend.scene
    original_volume=scene.volume
    original_solids=dict(scene.solids)
    sensor_geometry=getattr(backend,'_vision_geometry',None)
    sensor_cells=getattr(backend,'_vision_cells',None)
    sensor_cache=getattr(backend,'_vision_cache',None)
    (x0,x1),(y0,y1),(z0,z1)=original_volume
    # with_floor() already creates solids one column beyond volume and two
    # cells below it. Empty body space above that floor and one collision-owner
    # margin also belong to simulation truth, although Scene.air_cells omits it.
    bounds=((x0-2,x1+2),(y0-2,y1),(z0-2,z1+2))
    view=backend.truth.view()
    missing=tuple((x,y,z)
        for x in range(bounds[0][0],bounds[0][1]+1)
        for y in range(bounds[1][0],bounds[1][1]+1)
        for z in range(bounds[2][0],bounds[2][1]+1)
        if (x,y,z) not in scene.solids
        and view.cell((x,y,z)).knowledge is CellKnowledge.UNKNOWN)
    sequence=backend.sequence
    stamp=ObservationStamp(backend._truth_session,sequence,sequence,'sim',sequence)
    backend.truth.confirm_air(stamp,missing)
    backend.world=PhysicsWorldView(backend.truth.view(),JAVA_1_21_RULESET)
    return dict(kind='calculator_test_truth_floor_halo',bounds=bounds,
        added_air_cells=len(missing),solid_unchanged=scene.solids==original_solids,
        volume_unchanged=scene.volume==original_volume,
        sensor_unchanged=(getattr(backend,'_vision_geometry',None) is sensor_geometry
            and getattr(backend,'_vision_cells',None) is sensor_cells
            and getattr(backend,'_vision_cache',None) is sensor_cache),
        actor_knowledge_accessed=False)


def check():
    """Validate original missing-world repro and identical Native observations."""
    from dataclasses import replace
    import json,math
    from tests.sim.backend import Scene
    from tests.sim.native_vision import NativeVisionBackend
    from mc2p.motion_nav.physics_1_21 import step
    from mc2p.motion_nav.physics_types import TickInput,CalculationStatus
    from mc2p.motion_nav.world_model import WorldKnowledge,WorldSessionId
    scene=Scene({(x,63,z):'minecraft:stone' for x in range(-20,21)
        for z in range(-5,41)},((-20,20),(63,70),(-5,40))).with_floor()
    old=NativeVisionBackend([0],scene,(.5,64.,.5))
    new=NativeVisionBackend([0],scene,(.5,64.,.5))
    # Actor knowledge is a separate owner. Neither backend exposes this owner.
    actor=WorldKnowledge(WorldSessionId('independent-actor-check'))
    actor_revision=actor.view().geometry_revision
    before_geometry=dict(new._vision_geometry)
    before_cells=tuple(new._vision_cells)
    before_solids=dict(scene.solids)
    metadata=complete_truth_halo(new)
    assert metadata['solid_unchanged'] and metadata['volume_unchanged']
    assert metadata['sensor_unchanged']
    assert new.scene is scene and old.scene is scene
    assert new._vision_geometry==before_geometry
    assert new._vision_cells==before_cells
    assert scene.solids==before_solids
    requests=((-21,64,0),(-22,64,0),(-20,64,1),(0,64,1),(0,64,20))
    checked_poses=[]
    for position,yaw in (((.5,64.,.5),0.),((-19.68,64.,.5),90.),((-20.5,64.,.5),90.)):
        assert old.sense(position,1.62,yaw,0.,requests)==new.sense(position,1.62,yaw,0.,requests)
        checked_poses.append(dict(position=position,yaw=yaw))
    state=replace(old.state,position=(-19.68,64.,.5),
        velocity_blocks_per_tick=(-.2,-.0784000015258789,0.),yaw_radians=math.pi/2)
    command=TickInput(1.,0.,False,False,False,math.pi/2)
    original=step(state,command,old.world,JAVA_1_21_RULESET)
    padded=step(state,command,new.world,JAVA_1_21_RULESET)
    assert original.status is CalculationStatus.NEEDS_WORLD,original
    assert padded.status is CalculationStatus.OK,padded
    assert padded.next_state.position[0]<state.position[0]
    assert actor.view().geometry_revision==actor_revision
    assert actor.view().cell((-21,64,0)).knowledge is CellKnowledge.UNKNOWN
    # A state wholly inside the original truth domain must have identical math.
    inside_command=TickInput(1.,0.,False,False,False,0.)
    assert step(old.state,inside_command,old.world,JAVA_1_21_RULESET)==step(old.state,inside_command,new.world,JAVA_1_21_RULESET)
    old.close();new.close()
    result=dict(fixture_truth_padding=metadata,original_boundary_status=original.status.value,
        original_missing_cells=original.missing_cells,padded_boundary_status=padded.status.value,
        next_position=padded.next_state.position,unchanged_sensor_poses=checked_poses,
        unchanged_scene_solids=len(before_solids),unchanged_inside_physics=True,
        independent_actor_stays_unknown=True)
    print(json.dumps(result,ensure_ascii=False,indent=2))
    return result


if __name__=='__main__':
    check()
