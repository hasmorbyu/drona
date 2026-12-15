"""Bounded SITL camera and return trial, separate from exploration acceptance."""
import json
import math
import time

from navigation.exploration_pilot import ExplorationPilot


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
        request = dict(goal_id='return-entry',timeout_s=85.,xy_m=list(home))
        self.record(event='NAV_GOAL_TARGET',source_sim_s=state['clock_sim_s'],
                    goal_id=request['goal_id'],index=self.next_index,target_map_xy_m=home,
                    xy_m=home,frame='map',goal_map_revision=state['map_revision'])
        self.navigate_goal(self.next_index,request,home,state['map_pose'][2],z)
        self.check_camera()
        error = math.dist(self.observation()['map_pose'][:2],home)
        if error > .08:
            raise RuntimeError('outside entry tolerance')
        self.record(event='ENTRY_RETURNED',estimated_error_m=error)
