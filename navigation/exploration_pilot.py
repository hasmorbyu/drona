"""Bounded development exploration through the shared SITL navigator."""
import math
import time

from navigation.exploration import Frontier, V7, crossing_endpoint, safe_step, unresolved_opening
from navigation.junction import JunctionSurvey
from navigation.guidance import limit_velocity
from navigation.pilot import NavigationPilot
from navigation.safety import assess


class ExplorationPilot(NavigationPilot):
    success_marker = 'PASS_PHASE4_EXPLORATION_COMPONENT'

    def observe_openings(self,grid):
        if self.clear_revisions and grid.revision==self.clear_revisions[-1]:
            return
        if unresolved_opening(grid,self.planning_radius,self.confirmed_tags):
            self.clear_revisions.clear()
        else:
            self.clear_revisions=(self.clear_revisions+[grid.revision])[-2:]

    def execute_targets(self,goals,targets,z):
        if any(goal.get('xy_m') != [0,0] for goal,_,_ in targets):
            raise ValueError('exploration bootstrap accepts stationary scan turns only')
        super().execute_targets(goals,targets,z)
        policy = {'frontier':Frontier,'v7':V7}[self.args.exploration_policy]()
        mission = getattr(self.args,'mission',False)
        if mission:
            # Leave room for tracking error and map updates inside the
            # existing independent development boundary.
            policy.envelope = (tuple(targets[0][1]), self.max_extent-.20)
        self.authority_until = time.monotonic()+(320 if mission else 230)
        self.next_index = len(targets)
        self.clear_revisions = []
        self.visits = []
        survey = JunctionSurvey()
        scans = completed = rejected = retries = marginal = 0
        for index in range(40 if mission else 9):
            if mission:
                self.check_camera()
                battery=self.state.get('SYS_STATUS')
                if not battery or time.monotonic()-battery[0]>3 or not 0<=battery[1].battery_remaining<=100:
                    raise RuntimeError('battery data unavailable')
                if battery[1].battery_remaining <= 12:
                    raise RuntimeError('critical battery')
                if battery[1].battery_remaining<=35 or time.monotonic()+40>=self.authority_until:
                    self.record(event='RETURN_TRIGGER',reason='reserve')
                    return
            observation = self.observation()
            grid = self.current_grid(observation)
            x,y,yaw = observation['map_pose']
            if mission and completed and self.confirmed_tags:
                self.observe_openings(grid)
                if len(self.clear_revisions)>=2:
                    self.record(event='RETURN_TRIGGER',reason='confirmed tags and no remaining doorway-sized frontier',
                                checked_maps=self.clear_revisions)
                    return
            worker = self.executor.submit(policy.select,grid,(x,y),yaw,self.planning_radius)
            deadline = time.monotonic()+2.
            # Stay in the shared odom command loop while policy work runs.
            while not worker.done():
                if time.monotonic() >= deadline:
                    raise RuntimeError('exploration policy exceeded its decision budget')
                self.valid()
                state = self.observation()
                dt = self.control_dt(state)
                if dt is None:
                    self.pump(.01)
                    continue
                current = self.current_grid(state)
                safe = assess(self.safety_state(state,current.clearance(*state['map_pose'][:2]),(0.,0.)),
                              self.limits)
                if safe.action == 'LAND':
                    raise RuntimeError('exploration hold: '+safe.reason)
                zero = limit_velocity(self.previous_velocity,(0.,0.),dt,self.limits)
                self.send_velocity(zero,self.previous_yaw,z,state,action='HOLD',reason='POLICY_DECISION')
                self.pump(.03)
            decision = worker.result()
            self.record(event='EXPLORATION_DECISION',algorithm=policy.version,
                        status=decision.status,map_revision=grid.revision,
                        attempts=getattr(policy,'trace',[]))
            if decision.status == 'PLANNING_TIMEOUT':
                if retries < 2:
                    retries += 1
                    continue
                if mission and completed:
                    self.record(event='RETURN_TRIGGER',reason='policy retries exhausted')
                    return
            else:
                retries = 0
            goal = decision.goal
            look = survey.next_pose(grid,(x,y),*policy.envelope,self.planning_radius) if mission else None
            if look is not None:
                target,heading = look
                goal = None
                self.record(event='JUNCTION_SURVEY',target=target,bearing=heading)
            elif goal is None:
                if mission and completed and decision.status=='NO_SAFE_GOAL' and scans>=2:
                    self.record(event='RETURN_TRIGGER',reason='no reachable observation after scans')
                    return
                if decision.status == 'EXHAUSTED' and completed:
                    return
                if decision.status != 'NO_SAFE_GOAL' or scans >= 2:
                    raise RuntimeError('exploration stopped: '+decision.status)
                # A stationary change of heading can reveal gaps between rays.
                scans += 1
                target = (x,y)
                heading = yaw + (.45 if scans == 1 else -.9)
            else:
                # Reobserve before committing to a distant frontier.
                waypoint = next((pt for pt in goal.path[1:] if math.dist((x,y),pt)>.08),goal.xy)
                # Cross a visible constriction without scheduling a hover
                # in its throat. Every candidate still needs a clear sweep.
                target = safe_step(grid,(x,y),waypoint,self.planning_radius,
                                   max_step=1.6 if mission else .62)
                if target is None:
                    policy.record(goal,False)
                    self.record(event='EXPLORATION_NO_PROGRESS',index=index)
                    continue
                if mission:
                    target = crossing_endpoint(grid,(x,y),target,self.planning_radius,policy.envelope)
                    # Avoid committing to a marginal hover after a confirmed
                    # detection. Two sensor standard deviations are 4 cm.
                    if self.confirmed_tags and grid.clearance(*target)<self.planning_radius+.04:
                        policy.record(goal,False)
                        marginal += 1
                        self.record(event='MARGINAL_VIEW_REJECTED',target=target,attempt=marginal)
                        if marginal >= 3:
                            self.record(event='RETURN_TRIGGER',reason='no alternate hover clearance')
                            return
                        continue
                    marginal = 0
                heading = yaw
                # The forward camera, unlike the scanner, must turn to
                # observe lateral corridors. Ignore small course changes.
                # Backtracking toward the entry does not need a yaw reversal.
                # Preserve the side view while crossing the room for parallax.
                if (mission and math.dist((x,y),target) >= .35
                        and math.dist(target,targets[0][1]) >= math.dist((x,y),targets[0][1])-.1):
                    course = math.atan2(target[1]-y,target[0]-x)
                    if abs(math.remainder(course-yaw,2*math.pi)) > math.pi/4:
                        heading = course
            if math.dist(targets[0][1],target) > self.max_extent-.1:
                if mission and completed:
                    self.record(event='RETURN_TRIGGER',reason='exploration extent')
                    return
                raise RuntimeError('exploration goal outside bounded flight extent')
            request = {'goal_id':f'{policy.version}-{index}','timeout_s':35.,'xy_m':list(target)}
            ordinal = self.next_index
            self.next_index += 1
            self.record(event='NAV_GOAL_TARGET',source_sim_s=self.valid().time_boot_ms*.001,
                        goal_id=request['goal_id'],index=ordinal,target_map_xy_m=request['xy_m'],
                        xy_m=request['xy_m'],frame='map',goal_map_revision=grid.revision)
            try:
                started=time.monotonic()
                try:
                    self.navigate_goal(ordinal,request,target,heading,z)
                except RuntimeError as blocked:
                    if not mission or str(blocked)!='bounded navigation hold: NO_SAFE_PATH':
                        raise
                    state=self.observation()
                    position=tuple(state['map_pose'][:2])
                    current=self.current_grid(state)
                    remaining=request['timeout_s']-(time.monotonic()-started)
                    if (remaining<2 or math.hypot(*self.previous_velocity)>.001
                            or math.hypot(*state['odom_velocity'][:2])>.04
                            or not current.segment_clear(position,target,self.planning_radius)):
                        raise
                    # Reacquire the same target only if a fresh map now
                    # certifies the entire step. Keep the original deadline.
                    self.record(event='EXPLORATION_REACQUIRED',goal_id=request['goal_id'])
                    self.navigate_goal(ordinal,dict(request,timeout_s=remaining),target,heading,z)
            except RuntimeError as error:
                if str(error) != 'bounded navigation hold: NO_SAFE_PATH' or rejected >= 2:
                    raise
                state = self.observation()
                if (math.hypot(*self.previous_velocity) > .001 or
                        math.hypot(*state['odom_velocity'][:2]) > .04 or
                        self.current_grid(state).clearance(*state['map_pose'][:2]) <= self.planning_radius):
                    raise
                rejected += 1
                if goal is not None:
                    policy.record(goal,False)
                self.record(event='EXPLORATION_REJECTED',goal_id=request['goal_id'])
                continue
            if goal is not None:
                if mission:
                    stop = tuple(self.observation()['map_pose'][:2])
                    self.visits.append(stop)
                    policy.record_stop(goal,stop,self.limits.goal_tolerance_m)
                elif math.dist(target,goal.xy)<.01:
                    policy.record(goal,True)
                completed += 1
                if completed == 4 and not mission:
                    return
        if mission and completed:
            self.record(event='RETURN_TRIGGER',reason='observation budget exhausted')
            return
        raise RuntimeError('bounded exploration observation budget exhausted')
