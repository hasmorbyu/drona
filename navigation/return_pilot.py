"""Bounded SITL camera and return trial, separate from exploration acceptance."""
import json
import math
import time

from navigation.exploration_pilot import ExplorationPilot
from navigation.return_route import return_stops


class ReturnPilot(ExplorationPilot):
    success_marker = 'PASS_CAMERA_RETURN_COMPONENT'

    def check_camera(self):
        frame = self.args.output.parent/'rescue/current.json'
        data = json.loads(frame.read_text())
        now = self.observation()['clock_sim_s']
        if not 0 <= now-data['stamp_sim_s'] <= 1.:
            raise RuntimeError('camera observations unavailable or stale')
        self.confirmed_tags = tuple(sorted(tuple(t['grid_box']) for t in data['tags'] if t['observations']>=5))
        previous = getattr(self,'last_camera_stamp',None)
        if previous is not None:
            if data['stamp_sim_s'] < previous:
                raise RuntimeError('camera time reversed')
            if data['stamp_sim_s'] == previous:
                return
        self.last_camera_stamp = data['stamp_sim_s']
        self.record(event='CAMERA_OBSERVATION', source_sim_s=data['stamp_sim_s'],tags=data['tags'])

    def execute_targets(self,goals,targets,z):
        self.check_camera()
        super().execute_targets(goals,targets,z)
        self.check_camera()
        home = tuple(targets[0][1])
        state = self.observation()
        self.authority_until = time.monotonic()+90
        stops = (home,)
        if getattr(self.args,'mission',False):
            stops = return_stops(self.current_grid(state),self.visits,
                                 state['map_pose'][:2],home,self.planning_radius)
        for target in stops:
            state = self.observation()
            remaining = self.authority_until-time.monotonic()-5.
            if remaining < 1:
                raise RuntimeError('return authority budget exhausted')
            name = 'return-entry' if target == home else 'return-observation'
            request = dict(goal_id=name,timeout_s=min(59.,remaining),xy_m=list(target))
            self.record(event='NAV_GOAL_TARGET',source_sim_s=state['clock_sim_s'],
                        goal_id=name,index=self.next_index,target_map_xy_m=target,
                        xy_m=target,frame='map',goal_map_revision=state['map_revision'])
            self.navigate_goal(self.next_index,request,target,state['map_pose'][2],z)
            self.next_index += 1
            self.check_camera()
        error = math.dist(self.observation()['map_pose'][:2],home)
        if error > .08:
            raise RuntimeError('outside entry tolerance')
        self.record(event='ENTRY_RETURNED',estimated_error_m=error)
