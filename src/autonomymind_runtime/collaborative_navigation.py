"""Read-only local trajectory proposals from shared stationary reference evidence."""
import math
from dataclasses import replace
from .navigation import OccupancyGrid,Pose2,NavigationProfile,global_path,local_candidates
from .collaborative_evidence import occupied_sources
from .sensor_status import scan_status

def propose(snapshot,now,pose,config):
    grid=OccupancyGrid(**config["map"])
    if config["map_prior"]!="synthetic_free_reference":raise ValueError("explicit reference prior required")
    grid.free={(x,y) for x in range(grid.width) for y in range(grid.height)}
    cells=occupied_sources(snapshot,grid,now,allow_retained=bool(config.get("memory_s")))
    own={c for c,s in cells.items() if config["local_source"] in s}
    remote={c for c,s in cells.items() if set(config["remote_sources"])&s}
    fresh=occupied_sources(snapshot,grid,now)
    if config.get("require_scan_status"):
        sources={config["local_source"],*config["remote_sources"]}
        missing=sources-set(scan_status(snapshot,now,sources))
        if missing:raise ValueError("missing fresh scan status: "+",".join(sorted(missing)))
        if not own or not remote:raise ValueError("missing retained occupied evidence from one or more sources")
    elif not any(config["local_source"] in s for s in fresh.values()) or not any(set(config["remote_sources"])&s for s in fresh.values()):raise ValueError("both fresh sensor sources required")
    profile=NavigationProfile(**config["profile"])
    # Use identical inflated clearance in global and local checks.
    # Optional conservative omnidirectional planning envelope for the forward
    # LiDAR stop gate. Never reduces the existing footprint clearance.
    envelope=config.get("planning_clearance_m",0.)
    if not math.isfinite(envelope) or envelope<0:raise ValueError("invalid planning clearance")
    margin=max(profile.margin_m,envelope-profile.radius_m)
    profile=replace(profile,margin_m=margin+grid.resolution/math.sqrt(2))
    clearance=profile.radius_m+profile.margin_m
    grid.occupied=own
    before=global_path(grid,(pose.x,pose.y),config["goal"],clearance)
    grid.occupied=own|remote
    start_allowed=grid.traversable(grid.cell(pose.x,pose.y),clearance)
    goal_allowed=grid.traversable(grid.cell(*config["goal"]),clearance)
    route=global_path(grid,(pose.x,pose.y),config["goal"],clearance)
    candidates=local_candidates(grid,pose,route[1],profile) if len(route)>1 else []
    status="start_blocked" if not start_allowed else "goal_blocked" if not goal_allowed else "no_global_route" if not route else "no_local_candidate" if not candidates else "candidate_available"
    return {"planning_status":status,"start_traversable":start_allowed,"goal_traversable":goal_allowed,"effective_clearance_m":clearance,"world_revision":snapshot["revision"],"local_route":before,"shared_route":route,"remote_additional_cells":len(remote-own),
            "occupied_cells":[{"cell":list(c),"sources":sorted(cells[c]),"center":grid.center(c)} for c in sorted(grid.occupied)],
            "candidates":candidates,"coverage_complete":False,"motion_authorized":False}
