#pragma once
// UltraHand: a TotK-style build tool for any RigidBody3D.
//   grab / release   pick a body under a camera ray; its whole bonded assembly follows the camera
//   rotate / distance move the held assembly (velocity-driven, so it still collides)
//   bond             glue the held assembly to the nearest body within bond_distance (fixed joint)
//   unbond           detach the grabbed part from everything it is glued to (TotK's "shake")
//   save/build_blueprint  capture an assembly and rebuild it later (TotK's Autobuild)
// Parameter names follow the game's (UltraHandBondConnectLength, UltraHandAdjustAxisAngle, ...).
// Per-body opt-outs (metadata, any value): tk_no_grab, tk_no_bond, tk_no_align.

#include <godot_cpp/classes/node3d.hpp>
#include <godot_cpp/classes/rigid_body3d.hpp>

#include <unordered_map>
#include <vector>

namespace godot {

class UltraHand : public Node3D {
	GDCLASS(UltraHand, Node3D)

public:
	struct Bond {
		ObjectID a, b, joint;
	};
	struct Candidate {
		RigidBody3D *part = nullptr, *other = nullptr;
		Vector3 travel, point, normal; // travel moves `part` into contact; point is on `other`
		TypedArray<RID> exclude; // everything but `other`, for re-tests
	};

	bool grab();
	void release();
	bool is_holding() const { return held_id.is_valid(); }
	RigidBody3D *get_held() const;
	void rotate_held(Vector3 p_axis, float p_steps); // axis in camera space, steps of rotate_step degrees
	void adjust_distance(float p_delta);
	bool bond();
	int unbond();
	Dictionary get_bond_candidate();
	TypedArray<RigidBody3D> get_assembly(RigidBody3D *p_body);
	int get_bond_count() const { return (int)bonds.size(); }

	Dictionary save_blueprint(RigidBody3D *p_body);
	TypedArray<RigidBody3D> build_blueprint(const Dictionary &p_blueprint, const Transform3D &p_at, Node *p_parent);

	// _notification, not _ready/_physics_process overrides: a script extending UltraHand may define those.
	void _notification(int p_what);

	// properties
	NodePath camera_path;
	// Defaults are the game's shipped values (see README).
	float max_grab_distance = 30.0f;
	float near_distance = 1.0f, far_distance = 20.0f; // UltraHandMoveRangeNear/Far
	float move_range_upper = 8.9f, move_range_lower = -6.1f; // hold point height vs. camera
	float bond_distance = 3.0f; // UltraHandBondConnectLength
	float adjust_normal_angle = 20.0f; // UltraHandAdjustNormalAngle, degrees; 0 disables
	float adjust_axis_angle = 10.0f; // UltraHandAdjustAxisAngle, degrees; 0 disables
	float rotate_step = 45.0f;
	float cancel_distance = 6.0f; // release when the part is stuck this far from its target
	float max_speed = 20.0f;
	int max_parts = 21; // TotK's CombinedActorInfo holds 21 parts / 20 bonds

#define TK_PROP(type, name)                       \
	void set_##name(type v) { name = v; }         \
	type get_##name() const { return name; }
	TK_PROP(NodePath, camera_path)
	TK_PROP(float, max_grab_distance)
	TK_PROP(float, near_distance)
	TK_PROP(float, far_distance)
	TK_PROP(float, bond_distance)
	TK_PROP(float, adjust_axis_angle)
	TK_PROP(float, adjust_normal_angle)
	TK_PROP(float, move_range_upper)
	TK_PROP(float, move_range_lower)
	TK_PROP(float, rotate_step)
	TK_PROP(float, cancel_distance)
	TK_PROP(float, max_speed)
	TK_PROP(int, max_parts)
#undef TK_PROP

protected:
	static void _bind_methods();

private:
	ObjectID held_id;
	Transform3D hold_rel; // grabbed body relative to the hold frame (camera basis at hold point)
	float hold_distance = 5.0f;
	std::vector<ObjectID> held; // current assembly
	std::unordered_map<uint64_t, float> saved_gravity;
	std::vector<Bond> bonds;

	void tick(double p_delta);
	Transform3D hold_frame() const;
	void prune_bonds();
	std::vector<RigidBody3D *> assembly_of(RigidBody3D *p_body);
	void refresh_held();
	void set_held_gravity(RigidBody3D *p_body, bool p_held);
	Candidate find_candidate(const std::vector<RigidBody3D *> &p_parts);
	bool test_contact(RigidBody3D *p_part, const TypedArray<RID> &p_exclude, Vector3 p_motion, Candidate &r);
	void make_bond(RigidBody3D *p_a, RigidBody3D *p_b, Vector3 p_point);
};

} // namespace godot
