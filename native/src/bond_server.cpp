#include "bond_server.h"

#include <godot_cpp/classes/array_mesh.hpp>
#include <godot_cpp/classes/box_shape3d.hpp>
#include <godot_cpp/classes/hinge_joint3d.hpp>
#include <godot_cpp/classes/joint3d.hpp>
#include <godot_cpp/classes/physics_direct_body_state3d.hpp>
#include <godot_cpp/classes/physics_direct_space_state3d.hpp>
#include <godot_cpp/classes/physics_server3d.hpp>
#include <godot_cpp/classes/physics_shape_query_parameters3d.hpp>
#include <godot_cpp/classes/physics_test_motion_parameters3d.hpp>
#include <godot_cpp/classes/physics_test_motion_result3d.hpp>
#include <godot_cpp/classes/shape3d.hpp>
#include <godot_cpp/classes/world3d.hpp>
#include <godot_cpp/core/class_db.hpp>

#include <algorithm>
#include <unordered_set>

using namespace godot;

static RigidBody3D *rb(uint64_t p_id) { return Object::cast_to<RigidBody3D>(ObjectDB::get_instance(ObjectID(p_id))); }

// The one child that declares a joint, if any: a part with such a child is a hub and keeps its own body.
static Node *joint_declarer(RigidBody3D *p_part) {
	if (!p_part) return nullptr;
	for (int i = 0; i < p_part->get_child_count(); i++) {
		Node *c = p_part->get_child(i);
		if (c->has_method("tk_joint")) return c;
	}
	return nullptr;
}

bool BondServer::is_hub(RigidBody3D *p_part) const { return joint_declarer(p_part) != nullptr; }

int BondServer::get_joint_count() const {
	int n = 0;
	for (const auto &kv : joints) n += (int)kv.second.size();
	return n;
}

Joint3D *BondServer::get_joint(RigidBody3D *p_hub) {
	if (!p_hub) return nullptr;
	auto it = joints.find(p_hub->get_instance_id());
	return it != joints.end() && !it->second.empty() ? it->second.front().joint : nullptr;
}

bool BondServer::is_assembly(Object *p_body) const { return p_body && assemblies.count(p_body->get_instance_id()); }

std::vector<uint64_t> BondServer::ids_of(RigidBody3D *p_body) const {
	if (!p_body) return {};
	uint64_t id = p_body->get_instance_id();
	auto a = assemblies.find(id);
	if (a != assemblies.end()) return a->second.parts;
	auto p = parts.find(id);
	if (p != parts.end() && p->second.assembly) return assemblies.at(p->second.assembly).parts;
	return { id };
}

Transform3D BondServer::xform_of(uint64_t p_part) const {
	auto p = parts.find(p_part);
	if (p != parts.end() && p->second.assembly)
		if (RigidBody3D *a = rb(p->second.assembly)) return a->get_global_transform() * p->second.local;
	RigidBody3D *b = rb(p_part);
	return b ? b->get_global_transform() : Transform3D();
}

AABB BondServer::world_aabb(uint64_t p_part) {
	Part &p = parts[p_part];
	if (!p.aabb_ready) {
		RigidBody3D *b = rb(p_part);
		bool first = true;
		PackedInt32Array owners = b->get_shape_owners();
		for (int32_t o : owners) {
			Transform3D ot = b->shape_owner_get_transform(o);
			for (int i = 0; i < b->shape_owner_get_shape_count(o); i++) {
				Ref<Shape3D> s = b->shape_owner_get_shape(o, i);
				Ref<ArrayMesh> m = s.is_valid() ? s->get_debug_mesh() : Ref<ArrayMesh>();
				if (m.is_null()) continue;
				AABB a = ot.xform(m->get_aabb());
				p.aabb = first ? a : p.aabb.merge(a);
				first = false;
			}
		}
		p.aabb_ready = true;
	}
	return xform_of(p_part).xform(p.aabb);
}

// A part's current pose and point velocity, taken before its assembly is torn down.
BondServer::Snap BondServer::snap(uint64_t p_part) const {
	Snap s;
	RigidBody3D *b = rb(p_part);
	s.world = xform_of(p_part);
	s.mass = b->get_mass();
	auto p = parts.find(p_part);
	RigidBody3D *sim = p != parts.end() && p->second.assembly ? rb(p->second.assembly) : b;
	if (!sim) return s;
	Vector3 com = sim->get_global_transform().xform(
			sim->get_center_of_mass_mode() == RigidBody3D::CENTER_OF_MASS_MODE_CUSTOM ? sim->get_center_of_mass() : Vector3());
	s.ang = sim->get_angular_velocity();
	s.lin = sim->get_linear_velocity() + s.ang.cross(s.world.origin - com);
	return s;
}

void BondServer::absorb(uint64_t p_asm, uint64_t p_part, const Transform3D &p_frame, const Transform3D &p_world) {
	RigidBody3D *a = rb(p_asm), *b = rb(p_part);
	Part &p = parts[p_part];
	p.local = p_frame.affine_inverse() * p_world;
	PackedInt32Array owners = b->get_shape_owners();
	for (int32_t o : owners) {
		if (b->is_shape_owner_disabled(o)) continue;
		uint32_t no = a->create_shape_owner(b); // the owner object is the part: part_from_hit() relies on it
		a->shape_owner_set_transform(no, p.local * b->shape_owner_get_transform(o));
		for (int i = 0; i < b->shape_owner_get_shape_count(o); i++) a->shape_owner_add_shape(no, b->shape_owner_get_shape(o, i));
	}
	PhysicsServer3D::get_singleton()->body_set_space(b->get_rid(), RID()); // out of the simulation
	unmonitor(b); // its body no longer simulates, so it must not stay counted as monitored
	p.assembly = p_asm;
	assemblies[p_asm].parts.push_back(p_part);
}

// The assembly is filled with every shape while it is OUTSIDE the tree (not in a physics space), so the
// engine builds its compound shape once when it is added, instead of once per added shape.
uint64_t BondServer::make_assembly(const std::vector<uint64_t> &p_ids, const std::unordered_map<uint64_t, Snap> &p_snaps) {
	RigidBody3D *first = rb(p_ids[0]);
	const Transform3D frame = p_snaps.at(p_ids[0]).world;
	RigidBody3D *a = memnew(RigidBody3D);
	a->set_name("Assembly");
	a->set_transform(get_global_transform().affine_inverse() * frame);
	a->set_collision_layer(first->get_collision_layer());
	a->set_collision_mask(first->get_collision_mask());
	a->set_center_of_mass_mode(RigidBody3D::CENTER_OF_MASS_MODE_CUSTOM);
	uint64_t id = a->get_instance_id();
	assemblies[id];
	float m = 0.0f;
	Vector3 lin, ang;
	bool contacts = false;
	for (uint64_t p : p_ids) {
		const Snap &s = p_snaps.at(p);
		absorb(id, p, frame, s.world);
		if (rb(p)->has_meta("tk_contacts")) {
			monitored.insert(p); // the set holds parts; the pump resolves each to the body that simulates it
			contacts = true; // opt-in per part: the island monitors for it
		}
		m += s.mass;
		lin += s.lin * s.mass; // momentum-weighted, so a moving part glued to a resting build slows down, not the reverse
		ang += s.ang * s.mass;
	}
	flush_mass(id);
	add_child(a);
	if (contacts) monitor(a);
	a->set_linear_velocity(lin / m);
	a->set_angular_velocity(ang / m);
	return id;
}

void BondServer::retire(uint64_t p_asm) {
	drop_joints_to(p_asm);
	if (RigidBody3D *a = rb(p_asm)) {
		unmonitor(a);
		PhysicsServer3D::get_singleton()->body_set_space(a->get_rid(), RID());
		a->queue_free();
	}
	assemblies.erase(p_asm);
}

void BondServer::flush_mass(uint64_t p_asm) {
	Assembly &as = assemblies[p_asm];
	RigidBody3D *a = rb(p_asm);
	float m = 0.0f;
	Vector3 com;
	for (uint64_t id : as.parts) {
		RigidBody3D *b = rb(id);
		if (!b) continue;
		Vector3 c = b->get_center_of_mass_mode() == RigidBody3D::CENTER_OF_MASS_MODE_CUSTOM ? b->get_center_of_mass() : Vector3();
		m += b->get_mass();
		com += parts[id].local.xform(c) * b->get_mass();
	}
	if (a && m > 0.0f) {
		a->set_mass(m); // inertia stays automatic: derived from the compound shape
		a->set_center_of_mass(com / m);
	}
	as.synced = Transform3D(Basis(), Vector3(INFINITY, 0, 0)); // force a visual sync
}

// Re-weld `p_ids` (whole assemblies and lone parts, already out of their old assemblies) by connected component:
// every component of 2+ rigid parts becomes one fresh assembly, a lone part becomes its own body again, and a hub
// always keeps its own body, jointed to each neighbouring island.
void BondServer::regroup(const std::vector<uint64_t> &p_ids, const std::unordered_map<uint64_t, Snap> &p_snaps) {
	PhysicsServer3D *ps = PhysicsServer3D::get_singleton();
	for (uint64_t id : p_ids) scan_hub(id); // classify before the components are walked
	// Drop the joints of every part being rebuilt, not only those that end up lone: a demoted hub (a part whose
	// declarer went away) welds into a component and would otherwise keep a joint on a body absorb() took out of
	// the space. The candidate loop below rebuilds every joint that is still wanted.
	for (uint64_t id : p_ids) drop_joints(id);
	std::unordered_set<uint64_t> seen;
	std::vector<uint64_t> hubs;
	for (uint64_t id : p_ids) {
		if (seen.count(id)) continue;
		seen.insert(id);
		bool hub = parts[id].hub;
		if (!hub) {
			std::vector<uint64_t> comp = { id };
			for (size_t i = 0; i < comp.size(); i++) {
				auto it = adj.find(comp[i]);
				if (it == adj.end()) continue;
				for (uint64_t n : it->second)
					if (rigid_edge(comp[i], n) && seen.insert(n).second) comp.push_back(n);
			}
			if (comp.size() > 1) {
				make_assembly(comp, p_snaps);
				continue;
			}
		}
		// A hub or a lone part keeps its own body: back in the space, at its snap pose.
		if (hub) hubs.push_back(id);
		RigidBody3D *b = rb(id);
		const Snap &s = p_snaps.at(id);
		parts[id].assembly = 0;
		b->set_global_transform(s.world);
		ps->body_set_space(b->get_rid(), b->get_world_3d()->get_space());
		if (b->has_meta("tk_contacts")) { // a lone part or a hub keeps its own body: it monitors for itself
			monitored.insert(id);
			monitor(b);
		}
		b->set_linear_velocity(s.lin);
		b->set_angular_velocity(s.ang);
	}
	// A hub outside p_ids can still lose or gain an island when a neighbour regroups: retire() dropped its
	// joint, or a lone neighbour was absorbed into a new assembly. Rebuild every hub whose joints no longer
	// match its bonds, whether or not the hub itself was in the id set.
	std::unordered_set<uint64_t> cand(hubs.begin(), hubs.end());
	for (const auto &kv : joints) cand.insert(kv.first); // a hub that lost its last bond is not adjacent to p_ids any more
	for (uint64_t id : p_ids) {
		auto it = adj.find(id);
		if (it == adj.end()) continue;
		for (uint64_t n : it->second) {
			auto p = parts.find(n);
			if (p != parts.end() && p->second.hub) cand.insert(n);
		}
	}
	for (uint64_t h : cand) {
		auto hp = parts.find(h);
		if (hp == parts.end() || !hp->second.hub || !rb(h)) continue; // a demoted part keeps no joints
		std::vector<uint64_t> want = hub_islands(h);
		auto rec = joints.find(h);
		bool same = rec != joints.end() && rec->second.size() == want.size();
		for (size_t i = 0; same && i < want.size(); i++) {
			same = false;
			for (const JointRec &r : rec->second)
				if (r.island == want[i]) same = true;
		}
		if (same) continue;
		drop_joints(h);
		make_joints(h);
	}
}

// Read the hub fields off the declaring child. Called for every part of a regroup: a part can stop being one.
void BondServer::scan_hub(uint64_t p_part) {
	Part &p = parts[p_part];
	p.hub = false;
	p.anchor = Transform3D();
	p.limit_lower = -180.0f;
	p.limit_upper = 180.0f;
	p.motor_force = 20.0f;
	Node *c = joint_declarer(rb(p_part));
	if (!c) return;
	Dictionary d = c->call("tk_joint");
	p.hub = true;
	if (d.has("anchor")) p.anchor = d["anchor"];
	if (d.has("min")) p.limit_lower = d["min"];
	if (d.has("max")) p.limit_upper = d["max"];
	if (d.has("motor_force")) p.motor_force = d["motor_force"];
	if (p.limit_upper < p.limit_lower) p.limit_upper = p.limit_lower;
}

// One hinge per neighbouring island, none twice. Built after every island exists, so parts[n].assembly is current.
std::vector<uint64_t> BondServer::hub_islands(uint64_t p_hub) const {
	std::vector<uint64_t> out;
	auto it = adj.find(p_hub);
	if (it == adj.end()) return out;
	for (uint64_t n : it->second) {
		auto np = parts.find(n);
		uint64_t island = np != parts.end() && np->second.assembly ? np->second.assembly : n;
		if (island == p_hub || !rb(island)) continue;
		if (std::find(out.begin(), out.end(), island) == out.end()) out.push_back(island);
	}
	return out;
}

void BondServer::make_joints(uint64_t p_hub) {
	RigidBody3D *hub = rb(p_hub);
	if (!hub || parts.find(p_hub) == parts.end()) return;
	const Part &p = parts[p_hub];
	for (uint64_t island : hub_islands(p_hub)) {
		RigidBody3D *body = rb(island);
		HingeJoint3D *j = memnew(HingeJoint3D);
		add_child(j);
		Transform3D frame = hub->get_global_transform() * p.anchor;
		j->set_global_transform(frame);
		// Paths are relative to the joint, and assigning them caches each body's frame, so set the frame again after.
		j->set_node_a(j->get_path_to(body));
		j->set_node_b(j->get_path_to(hub));
		if (p.limit_lower > -180.0f || p.limit_upper < 180.0f) {
			j->set_flag(HingeJoint3D::FLAG_USE_LIMIT, true);
			// tk_joint() declares degrees; the hinge's limits are radians.
			j->set_param(HingeJoint3D::PARAM_LIMIT_LOWER, Math::deg_to_rad(p.limit_lower));
			j->set_param(HingeJoint3D::PARAM_LIMIT_UPPER, Math::deg_to_rad(p.limit_upper));
		}
		// No manual collision exception: exclude_nodes_from_collision defaults to true, and the joint owns the pair.
		j->set_param(HingeJoint3D::PARAM_MOTOR_MAX_IMPULSE, p.motor_force);
		j->set_global_transform(frame);
		joints[p_hub].push_back({ island, j });
	}
}

// Free immediately (never queue_free: the island a joint points at may be freed in this same call).
void BondServer::drop_joints(uint64_t p_hub) {
	auto it = joints.find(p_hub);
	if (it == joints.end()) return;
	for (const JointRec &r : it->second) {
		if (!r.joint) continue;
		remove_child(r.joint);
		memdelete(r.joint);
	}
	joints.erase(it);
}

void BondServer::drop_joints_to(uint64_t p_island) {
	for (auto it = joints.begin(); it != joints.end();) {
		std::vector<JointRec> &recs = it->second;
		for (size_t i = 0; i < recs.size();) {
			if (recs[i].island != p_island) {
				i++;
				continue;
			}
			if (recs[i].joint) {
				remove_child(recs[i].joint);
				memdelete(recs[i].joint);
			}
			recs.erase(recs.begin() + i);
		}
		it = recs.empty() ? joints.erase(it) : std::next(it);
	}
}

bool BondServer::rigid_edge(uint64_t p_a, uint64_t p_b) const {
	auto a = parts.find(p_a), b = parts.find(p_b);
	if (a == parts.end() || b == parts.end() || a->second.hub || b->second.hub) return false;
	auto it = adj.find(p_a);
	return it != adj.end() && std::find(it->second.begin(), it->second.end(), p_b) != it->second.end();
}

// Snapshot every part of the given bodies, tear their assemblies down, and regroup by the current bonds.
// Parts that were freed or left the tree while welded are forgotten here, with their bonds.
void BondServer::reweld(const std::vector<uint64_t> &p_ids) {
	std::unordered_map<uint64_t, Snap> snaps;
	std::unordered_set<uint64_t> old;
	std::vector<uint64_t> alive;
	for (uint64_t id : p_ids) {
		RigidBody3D *b = rb(id);
		auto p = parts.find(id);
		if (p != parts.end() && p->second.assembly) old.insert(p->second.assembly);
		if (!b || !b->is_inside_tree()) {
			for (uint64_t n : adj[id]) {
				std::vector<uint64_t> &v = adj[n];
				v.erase(std::remove(v.begin(), v.end(), id), v.end());
				bond_count--;
			}
			adj.erase(id);
			parts.erase(id);
			drop_joints(id);
			monitored.erase(id); // a part that left the tree takes its monitoring with it
			unmonitor(b);
			continue;
		}
		snaps[id] = snap(id);
		alive.push_back(id);
	}
	for (uint64_t a : old) retire(a);
	if (!alive.empty()) regroup(alive, snaps);
}

std::vector<uint64_t> BondServer::component(uint64_t p_part) const {
	std::vector<uint64_t> comp = { p_part };
	std::unordered_set<uint64_t> seen = { p_part };
	for (size_t i = 0; i < comp.size(); i++) {
		auto it = adj.find(comp[i]);
		if (it == adj.end()) continue;
		for (uint64_t n : it->second)
			if (seen.insert(n).second) comp.push_back(n);
	}
	return comp;
}

// Every part reachable from `p_part` over all bonds, across hubs and their joints. An island id (a body the
// server made) is accepted too and resolved to its parts, so get_parts(body_of(part)) keeps working.
std::vector<uint64_t> BondServer::build_of(uint64_t p_part) const {
	std::vector<uint64_t> out;
	auto a = assemblies.find(p_part);
	if (a != assemblies.end()) {
		for (uint64_t id : a->second.parts) out.push_back(id);
	} else {
		out.push_back(p_part);
	}
	std::unordered_set<uint64_t> in(out.begin(), out.end());
	for (size_t i = 0; i < out.size(); i++) {
		auto it = adj.find(out[i]);
		if (it == adj.end()) continue;
		for (uint64_t n : it->second)
			if (in.insert(n).second) out.push_back(n);
	}
	return out;
}

// The build's biggest island: a hub is light, so the hand carries the welded mass it hangs off. On a count tie an
// island beats a hub (a wheel between two single-part planks must not be what the hand carries), then the lowest id.
RigidBody3D *BondServer::lead_body(RigidBody3D *p_part) const {
	if (!p_part) return nullptr;
	std::unordered_map<uint64_t, size_t> count;
	for (uint64_t id : build_of(p_part->get_instance_id())) {
		auto p = parts.find(id);
		count[p != parts.end() && p->second.assembly ? p->second.assembly : id]++;
	}
	uint64_t best = 0;
	size_t most = 0;
	bool best_is_hub = true;
	for (const auto &kv : count) {
		auto p = parts.find(kv.first);
		bool hub = p != parts.end() && p->second.hub;
		bool win = kv.second > most;
		if (kv.second == most) win = hub != best_is_hub ? !hub : kv.first < best;
		if (!win) continue;
		best = kv.first;
		most = kv.second;
		best_is_hub = hub;
	}
	return rb(best);
}

// Simulated bodies in a build, given its parts: one per welded island, one per hub (a hub keeps its own body).
int BondServer::islands_of(const std::vector<uint64_t> &p_build) const {
	std::unordered_set<uint64_t> islands;
	for (uint64_t id : p_build) {
		auto p = parts.find(id);
		islands.insert(p != parts.end() && p->second.assembly ? p->second.assembly : id);
	}
	return (int)islands.size();
}

int BondServer::get_island_count(RigidBody3D *p_part_or_body) const {
	std::vector<uint64_t> ids = ids_of(p_part_or_body);
	return ids.empty() ? 0 : islands_of(build_of(ids[0]));
}

bool BondServer::add_edge(uint64_t p_a, uint64_t p_b) {
	std::vector<uint64_t> &na = adj[p_a];
	if (p_a == p_b || std::find(na.begin(), na.end(), p_b) != na.end()) return false;
	na.push_back(p_b);
	adj[p_b].push_back(p_a);
	bond_count++;
	return true;
}

void BondServer::remove_edge(uint64_t p_a, uint64_t p_b) {
	for (auto [x, y] : { std::pair{ p_a, p_b }, std::pair{ p_b, p_a } }) {
		std::vector<uint64_t> &v = adj[x];
		v.erase(std::remove(v.begin(), v.end(), y), v.end());
	}
	bond_count--;
}

bool BondServer::bond(RigidBody3D *p_a, RigidBody3D *p_b) {
	ERR_FAIL_COND_V(!p_a || !p_b, false);
	Array one;
	one.push_back(Array::make(p_a, p_b));
	return bond_all(one) == 1;
}

// Add many bonds, then weld once: each affected group is rebuilt a single time however many bonds join it.
// Bonds that would grow a group past max_parts are refused (the rest are kept); a batch that would pass
// max_islands is refused whole. Returns the bonds added.
int BondServer::bond_all(const Array &p_pairs) {
	// Union-find over the groups this batch joins, so the max_parts check is O(1) per bond. A group starts
	// as an existing assembly (keyed by its id) or a lone part.
	std::unordered_map<uint64_t, uint64_t> up;
	std::unordered_map<uint64_t, size_t> size;
	auto group = [&](uint64_t part) {
		auto p = parts.find(part);
		uint64_t g = p != parts.end() && p->second.assembly ? p->second.assembly : part;
		if (!up.count(g)) {
			up[g] = g;
			size[g] = g == part ? 1 : assemblies[g].parts.size();
		}
		while (up[g] != g) g = up[g] = up[up[g]];
		return g;
	};
	std::vector<uint64_t> touched;
	std::vector<std::pair<uint64_t, uint64_t>> added_edges;
	int added = 0;
	for (int i = 0; i < p_pairs.size(); i++) {
		Array pair = p_pairs[i];
		RigidBody3D *a = Object::cast_to<RigidBody3D>(pair[0]), *b = Object::cast_to<RigidBody3D>(pair[1]);
		ERR_CONTINUE(!a || !b || is_assembly(a) || is_assembly(b) || !a->is_inside_tree() || !b->is_inside_tree());
		uint64_t ia = a->get_instance_id(), ib = b->get_instance_id();
		if (is_hub(a) && is_hub(b)) continue; // an articulated edge has exactly one articulated endpoint
		uint64_t ga = group(ia), gb = group(ib);
		if (ga != gb && size[ga] + size[gb] > (size_t)max_parts) continue;
		if (!add_edge(ia, ib)) continue;
		if (ga != gb) {
			up[gb] = ga;
			size[ga] += size[gb];
		}
		added++;
		added_edges.push_back({ ia, ib });
		touched.push_back(ia);
		touched.push_back(ib);
	}
	if (!added) return 0;
	std::vector<uint64_t> ids;
	std::unordered_set<uint64_t> in;
	for (uint64_t t : touched)
		if (!in.count(t))
			for (uint64_t id : component(t))
				if (in.insert(id).second) ids.push_back(id);
	reweld(ids);
	// The island count belongs to the whole build, and touched holds two entries per bond: count each build once
	// and answer every later part of it from the parts the one walk found.
	std::unordered_set<uint64_t> counted;
	for (uint64_t t : touched) {
		if (counted.count(t)) continue; // this build has been counted already
		std::vector<uint64_t> build = build_of(t); // a part freed mid-batch counts 1 here, 0 before: only max_islands <= 0 sees that
		if (islands_of(build) > max_islands) { // a refusal is a normal outcome: undo the batch, log nothing
			for (auto [x, y] : added_edges) remove_edge(x, y);
			reweld(ids);
			return 0;
		}
		counted.insert(build.begin(), build.end());
	}
	return added;
}

int BondServer::unbond(RigidBody3D *p_part) {
	ERR_FAIL_NULL_V(p_part, 0);
	uint64_t id = p_part->get_instance_id();
	auto it = adj.find(id);
	if (it == adj.end() || it->second.empty()) return 0;
	std::vector<uint64_t> group = build_of(id); // the build: joints and islands around the part are rebuilt too
	std::vector<uint64_t> nbrs = it->second;
	for (uint64_t o : nbrs) remove_edge(id, o);
	reweld(group); // regroup() rebuilds the joints of every hub next to the rewelded parts
	return (int)nbrs.size();
}

// Re-copy the shapes of parts whose collision changed into the assembly that simulates them, one rewrite per
// assembly however many of its parts are listed. A lone or unknown part is left alone: its own body is the truth.
// Returns the assemblies refreshed.
int BondServer::refresh_parts(const Array &p_parts) {
	std::unordered_map<uint64_t, std::vector<uint64_t>> groups;
	for (int i = 0; i < p_parts.size(); i++) {
		RigidBody3D *b = Object::cast_to<RigidBody3D>(p_parts[i]);
		if (!b) continue;
		uint64_t id = b->get_instance_id();
		auto p = parts.find(id);
		if (p == parts.end() || !p->second.assembly || !rb(id)) continue;
		std::vector<uint64_t> &group = groups[p->second.assembly];
		if (std::find(group.begin(), group.end(), id) == group.end()) group.push_back(id); // twice in the list, once copied
	}
	PhysicsServer3D *ps = PhysicsServer3D::get_singleton();
	for (const auto &kv : groups) {
		RigidBody3D *a = rb(kv.first);
		if (!a) continue;
		const std::vector<uint64_t> &ids = kv.second;
		RID space = ps->body_get_space(a->get_rid());
		// Out of the space for the whole rewrite, so the compound shape is rebuilt once when it goes back in,
		// not once per added shape.
		ps->body_set_space(a->get_rid(), RID());
		const Vector3 lin = a->get_linear_velocity(), ang = a->get_angular_velocity();
		const Transform3D xform = a->get_global_transform();
		std::vector<int32_t> stale;
		for (int32_t o : a->get_shape_owners()) {
			Object *owner = a->shape_owner_get_owner(o);
			if (owner && std::find(ids.begin(), ids.end(), owner->get_instance_id()) != ids.end()) stale.push_back(o);
		}
		for (auto it = stale.rbegin(); it != stale.rend(); ++it) a->remove_shape_owner(*it); // last first: the indices shift
		for (uint64_t id : ids) {
			RigidBody3D *b = rb(id);
			Part &p = parts[id];
			for (int32_t o : b->get_shape_owners()) {
				if (b->is_shape_owner_disabled(o)) continue;
				uint32_t no = a->create_shape_owner(b); // the owner object is the part: part_from_hit() relies on it
				a->shape_owner_set_transform(no, p.local * b->shape_owner_get_transform(o));
				for (int i = 0; i < b->shape_owner_get_shape_count(o); i++) a->shape_owner_add_shape(no, b->shape_owner_get_shape(o, i));
			}
			p.aabb_ready = false; // the cached part box describes the shapes it had before
		}
		flush_mass(kv.first);
		ps->body_set_space(a->get_rid(), space);
		if (a->get_global_transform() != xform) a->set_global_transform(xform);
		a->set_linear_velocity(lin);
		a->set_angular_velocity(ang);
	}
	return (int)groups.size();
}

RigidBody3D *BondServer::body_of(RigidBody3D *p_part) const {
	if (!p_part) return nullptr;
	auto p = parts.find(p_part->get_instance_id());
	return p != parts.end() && p->second.assembly ? rb(p->second.assembly) : p_part;
}

// A force at a part's origin, on the body that simulates it (its island, or itself if it is a hub).
void BondServer::apply_at_part(RigidBody3D *p_body, RigidBody3D *p_part, const Vector3 &p_force) {
	ERR_FAIL_NULL(p_part);
	RigidBody3D *b = p_body ? p_body : body_of(p_part);
	ERR_FAIL_NULL(b);
	Vector3 at = xform_of(p_part->get_instance_id()).origin;
	// Godot's position is an offset from the body's origin in global coordinates, so the world point is origin + offset.
	b->apply_force(p_force, at - b->get_global_transform().origin);
}

RigidBody3D *BondServer::part_from_hit(Object *p_collider, int p_shape) const {
	RigidBody3D *c = Object::cast_to<RigidBody3D>(p_collider);
	if (!c || !is_assembly(c)) return c;
	if (p_shape < 0 || p_shape >= PhysicsServer3D::get_singleton()->body_get_shape_count(c->get_rid())) return nullptr;
	return Object::cast_to<RigidBody3D>(c->shape_owner_get_owner(c->shape_find_owner(p_shape)));
}

TypedArray<RigidBody3D> BondServer::get_parts(RigidBody3D *p_part_or_body) const {
	TypedArray<RigidBody3D> out;
	for (uint64_t id : build_of(p_part_or_body ? p_part_or_body->get_instance_id() : 0))
		if (RigidBody3D *b = rb(id)) out.push_back(b);
	return out;
}

Array BondServer::get_bond_pairs(const TypedArray<RigidBody3D> &p_parts) const {
	std::unordered_map<uint64_t, int> index;
	for (int i = 0; i < p_parts.size(); i++) index[Object::cast_to<Object>(p_parts[i])->get_instance_id()] = i;
	Array out;
	for (auto &[id, i] : index) {
		auto it = adj.find(id);
		if (it == adj.end()) continue;
		for (uint64_t n : it->second) {
			auto j = index.find(n);
			if (j != index.end() && j->second > i) out.push_back(Array::make(i, j->second));
		}
	}
	return out;
}

Transform3D BondServer::get_part_transform(RigidBody3D *p_part) const {
	return p_part ? xform_of(p_part->get_instance_id()) : Transform3D();
}

// Nearest other body within p_distance of p_body (a lone part or an assembly of up to max_parts).
// Querying every part every frame would cost max_parts shape queries; instead:
//   1. one box query over the whole build finds the few bodies nearby,
//   2. per body, cached part AABBs pick the 4 nearest parts (plain math, no physics),
//   3. only those parts get a rest_info probe (for the direction) and a test motion of the WHOLE body
//      along it, which yields the exact gap and which part touches which.
Dictionary BondServer::find_bond(RigidBody3D *p_body, float p_distance) {
	Dictionary best;
	ERR_FAIL_NULL_V(p_body, best);
	PhysicsServer3D *ps = PhysicsServer3D::get_singleton();
	PhysicsDirectSpaceState3D *space = get_world_3d()->get_direct_space_state();
	std::vector<uint64_t> held = ids_of(p_body);
	std::vector<AABB> boxes;
	AABB all;
	for (size_t i = 0; i < held.size(); i++) {
		boxes.push_back(world_aabb(held[i]));
		all = i ? all.merge(boxes[i]) : boxes[i];
	}
	Ref<BoxShape3D> box;
	box.instantiate();
	box->set_size(all.size + Vector3(2, 2, 2) * p_distance);
	Ref<PhysicsShapeQueryParameters3D> q;
	q.instantiate();
	q->set_shape(box);
	q->set_transform(Transform3D(Basis(), all.get_center()));
	q->set_collision_mask(p_body->get_collision_mask());
	q->set_exclude(TypedArray<RID>::make(p_body->get_rid()));
	TypedArray<Dictionary> hits = space->intersect_shape(q, 64);

	std::vector<RID> hit_rids;
	std::vector<RigidBody3D *> others;
	for (int h = 0; h < hits.size(); h++) {
		Dictionary hit = hits[h];
		hit_rids.push_back(hit["rid"]);
		if (RigidBody3D *o = Object::cast_to<RigidBody3D>(ObjectDB::get_instance(ObjectID(uint64_t(hit["collider_id"])))))
			if (std::find(others.begin(), others.end(), o) == others.end()) others.push_back(o);
	}

	Ref<PhysicsShapeQueryParameters3D> rq;
	rq.instantiate();
	rq->set_margin(p_distance);
	rq->set_collision_mask(p_body->get_collision_mask());
	Ref<PhysicsTestMotionParameters3D> mp;
	mp.instantiate();
	mp->set_margin(0.001f);
	Ref<PhysicsTestMotionResult3D> res;
	res.instantiate();
	float best_d = INFINITY;

	for (RigidBody3D *o : others) {
		TypedArray<RID> ex;
		ex.push_back(p_body->get_rid());
		for (const RID &r : hit_rids)
			if (r != o->get_rid()) ex.push_back(r);
		AABB oa;
		std::vector<uint64_t> oids = ids_of(o);
		for (size_t i = 0; i < oids.size(); i++) oa = i ? oa.merge(world_aabb(oids[i])) : world_aabb(oids[i]);
		std::vector<std::pair<float, size_t>> near;
		for (size_t i = 0; i < held.size(); i++)
			if (boxes[i].grow(p_distance).intersects(oa)) near.push_back({ boxes[i].get_center().distance_squared_to(oa.get_center()), i });
		size_t n = std::min<size_t>(near.size(), 4); // ponytail: 4 nearest by AABB centre; a long thin part can be misranked
		std::partial_sort(near.begin(), near.begin() + n, near.end());
		for (size_t k = 0; k < n; k++) {
			RigidBody3D *part = rb(held[near[k].second]);
			if (!part || part->has_meta("tk_no_bond")) continue;
			Transform3D px = xform_of(held[near[k].second]);
			PackedInt32Array owners = part->get_shape_owners();
			for (int32_t ow : owners) {
				for (int i = 0; i < part->shape_owner_get_shape_count(ow); i++) {
					rq->set_shape_rid(part->shape_owner_get_shape(ow, i)->get_rid());
					rq->set_transform(px * part->shape_owner_get_transform(ow));
					rq->set_exclude(ex);
					Dictionary rest = space->get_rest_info(rq);
					if (rest.is_empty()) continue;
					mp->set_from(p_body->get_global_transform());
					mp->set_motion(-Vector3(rest["normal"]) * (p_distance * 2.0f));
					mp->set_exclude_bodies(ex);
					if (!ps->body_test_motion(p_body->get_rid(), mp, res) || res->get_collider_id() != o->get_instance_id()) continue;
					float d = res->get_travel().length();
					if (d >= best_d) continue;
					RigidBody3D *mine = part_from_hit(p_body, res->get_collision_local_shape());
					RigidBody3D *theirs = part_from_hit(o, res->get_collider_shape());
					if (!mine || !theirs || theirs->has_meta("tk_no_bond") || mine->has_meta("tk_no_bond")) continue;
					best_d = d;
					best["part"] = mine;
					best["other"] = theirs;
					best["other_body"] = o;
					best["travel"] = res->get_travel();
					best["point"] = res->get_collision_point();
					best["normal"] = res->get_collision_normal();
					best["from"] = res->get_collision_point() - res->get_travel();
				}
			}
		}
	}
	return best;
}

void BondServer::sync() {
	// A hub or island freed without a weld touching it leaves its joint behind; the joints map is the only
	// record of it.
	std::vector<uint64_t> stale;
	for (const auto &kv : joints) {
		bool dead = !rb(kv.first);
		for (const JointRec &r : kv.second) dead = dead || !rb(r.island);
		if (dead) stale.push_back(kv.first);
	}
	for (uint64_t h : stale) drop_joints(h);
	std::vector<uint64_t> broken;
	for (auto &[id, as] : assemblies) {
		RigidBody3D *a = rb(id);
		if (!a) { broken.push_back(id); continue; }
		Transform3D t = a->get_global_transform();
		if (t == as.synced) continue; // asleep or still: nothing to move
		as.synced = t;
		for (uint64_t p : as.parts) {
			RigidBody3D *b = rb(p);
			if (!b) { broken.push_back(id); break; }
			b->set_global_transform(t * parts[p].local);
		}
	}
	for (uint64_t id : broken) {
		auto it = assemblies.find(id);
		if (it != assemblies.end()) reweld(std::vector<uint64_t>(it->second.parts));
	}
}

// Contact monitoring is opt-in per part (tk_contacts). `monitored` holds the opted-in parts, so the pump returns at
// once when nobody opted in; a part entering or leaving an island keeps its id and the pump re-resolves the body.
void BondServer::monitor(RigidBody3D *p_body) {
	if (!p_body || p_body->is_contact_monitor_enabled()) return;
	p_body->set_contact_monitor(true);
	// shortcut: a body reports at most 4 contacts per step, so break-on-impact on a big build misses most impacts;
	// upgrade to a settable max_contacts on BondServer when a consumer needs more than four.
	p_body->set_max_contacts_reported(4);
}

void BondServer::unmonitor(RigidBody3D *p_body) {
	if (!p_body || !p_body->is_contact_monitor_enabled()) return;
	p_body->set_contact_monitor(false);
}

// Island contacts, per part. A welded part has no body of its own, so the island's contacts are mapped back
// through the shape that touched, and only a part that opted into tk_contacts is looked at at all: a build with no
// opt-in reports nothing and the pump returns before it walks anything.
void BondServer::pump_contacts() {
	if (monitored.empty()) return; // no part opted in: nothing to read, and no per-frame walk at all
	PhysicsServer3D *ps = PhysicsServer3D::get_singleton();
	// The set holds parts, not bodies: resolve each to the body that simulates it, one entry per body, since every
	// welded part of an island shares the island's body. An id whose part is gone is dropped here, not leaked.
	std::vector<uint64_t> bodies;
	for (auto it = monitored.begin(); it != monitored.end();) {
		if (!rb(*it)) {
			it = monitored.erase(it); // freed while opted in
			continue;
		}
		auto p = parts.find(*it);
		uint64_t body = p != parts.end() && p->second.assembly ? p->second.assembly : *it;
		if (rb(body) && std::find(bodies.begin(), bodies.end(), body) == bodies.end()) bodies.push_back(body);
		++it;
	}
	// Contacts are copied out as ids before anything is emitted: a handler may unbond, bond or free, which
	// invalidates these containers and the borrowed body state alike.
	struct Contact {
		uint64_t part, other;
		Vector3 point, normal, impulse;
	};
	std::vector<Contact> found;
	for (uint64_t id : bodies) {
		RigidBody3D *body = rb(id);
		if (!body || !body->is_contact_monitor_enabled()) continue;
		// shortcut: a sleeping body reports nothing, upgrade to change-detection if script-moved statics must be heard.
		if (body->is_sleeping()) continue;
		PhysicsDirectBodyState3D *st = ps->body_get_direct_state(body->get_rid());
		if (!st) continue;
		int contacts = st->get_contact_count();
		for (int i = 0; i < contacts; i++) {
			RigidBody3D *part = part_from_hit(body, st->get_contact_local_shape(i));
			Object *other = st->get_contact_collider_object(i);
			if (!part || !other) continue;
			found.push_back({ part->get_instance_id(), other->get_instance_id(), st->get_contact_local_position(i),
					st->get_contact_local_normal(i), st->get_contact_impulse(i) });
		}
	}
	for (const Contact &c : found) {
		RigidBody3D *part = rb(c.part);
		Object *other = ObjectDB::get_instance(ObjectID(c.other));
		if (!part || !other) continue; // a handler freed one end: the contact is stale
		emit_signal("part_contact", part, other, c.point, c.normal, c.impulse);
	}
}

void BondServer::_notification(int p_what) {
	switch (p_what) {
		case NOTIFICATION_READY:
			add_to_group("bond_server"); // devices find the server through this group
			set_process_internal(true);
			set_physics_process_internal(true);
			break;
		case NOTIFICATION_INTERNAL_PROCESS:
			sync();
			break;
		case NOTIFICATION_INTERNAL_PHYSICS_PROCESS:
			pump_contacts();
			break;
	}
}

void BondServer::_bind_methods() {
	ClassDB::bind_method(D_METHOD("bond", "a", "b"), &BondServer::bond);
	ClassDB::bind_method(D_METHOD("bond_all", "pairs"), &BondServer::bond_all);
	ClassDB::bind_method(D_METHOD("unbond", "part"), &BondServer::unbond);
	ClassDB::bind_method(D_METHOD("refresh_parts", "parts"), &BondServer::refresh_parts);
	ClassDB::bind_method(D_METHOD("body_of", "part"), &BondServer::body_of);
	ClassDB::bind_method(D_METHOD("apply_at_part", "body", "part", "force"), &BondServer::apply_at_part);
	ClassDB::bind_method(D_METHOD("lead_body", "part"), &BondServer::lead_body);
	ClassDB::bind_method(D_METHOD("part_from_hit", "collider", "shape"), &BondServer::part_from_hit);
	ClassDB::bind_method(D_METHOD("is_assembly", "body"), &BondServer::is_assembly);
	ClassDB::bind_method(D_METHOD("get_parts", "part_or_body"), &BondServer::get_parts);
	ClassDB::bind_method(D_METHOD("get_bond_pairs", "parts"), &BondServer::get_bond_pairs);
	ClassDB::bind_method(D_METHOD("get_part_transform", "part"), &BondServer::get_part_transform);
	ClassDB::bind_method(D_METHOD("get_bond_count"), &BondServer::get_bond_count);
	ClassDB::bind_method(D_METHOD("is_hub", "part"), &BondServer::is_hub);
	ClassDB::bind_method(D_METHOD("get_joint_count"), &BondServer::get_joint_count);
	ClassDB::bind_method(D_METHOD("get_joint", "hub"), &BondServer::get_joint);
	ClassDB::bind_method(D_METHOD("find_bond", "body", "distance"), &BondServer::find_bond);
	ClassDB::bind_method(D_METHOD("set_max_parts", "value"), &BondServer::set_max_parts);
	ClassDB::bind_method(D_METHOD("get_max_parts"), &BondServer::get_max_parts);
	ADD_PROPERTY(PropertyInfo(Variant::INT, "max_parts"), "set_max_parts", "get_max_parts");
	ClassDB::bind_method(D_METHOD("get_island_count", "part_or_body"), &BondServer::get_island_count);
	ClassDB::bind_method(D_METHOD("set_max_islands", "value"), &BondServer::set_max_islands);
	ClassDB::bind_method(D_METHOD("get_max_islands"), &BondServer::get_max_islands);
	ADD_PROPERTY(PropertyInfo(Variant::INT, "max_islands"), "set_max_islands", "get_max_islands");
	ADD_SIGNAL(MethodInfo("part_contact",
			PropertyInfo(Variant::OBJECT, "part", PROPERTY_HINT_NODE_TYPE, "RigidBody3D"),
			PropertyInfo(Variant::OBJECT, "other", PROPERTY_HINT_NODE_TYPE, "Node"),
			PropertyInfo(Variant::VECTOR3, "point"),
			PropertyInfo(Variant::VECTOR3, "normal"),
			PropertyInfo(Variant::VECTOR3, "impulse")));
}
