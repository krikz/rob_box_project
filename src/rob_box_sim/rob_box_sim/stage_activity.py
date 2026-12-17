"""Подвижные части жителей этажа. На месте остаются стул, опора ног и габарит для навигации."""

from __future__ import annotations

import xml.etree.ElementTree as ET

from rob_box_sim import stage_mesh as mesh
from rob_box_sim import stage_people as people
from rob_box_sim import stage_plumber as plumber


def activity_for(f):
    if f.portrait == mesh.PLUMBER:
        return "plumber"
    if f.sits and f.role == "посетитель столовой":
        return "eat"
    if f.sits and (f.role.endswith("за столом") or f.role == "декан"):
        return "desk"
    return "sit" if f.sits else "stand"


def _shape(link, name, pose, kind, size, color, transparency=0):
    v = ET.SubElement(link, "visual", name=name)
    ET.SubElement(v, "pose").text = pose
    primitive = ET.SubElement(ET.SubElement(v, "geometry"), kind)
    for field, value in size.items():
        ET.SubElement(primitive, field).text = value
    material = ET.SubElement(v, "material")
    for field in ("ambient", "diffuse"):
        ET.SubElement(material, field).text = color + " 1"
    if transparency:
        ET.SubElement(v, "transparency").text = str(transparency)


def _props(base, activity):
    if activity == "eat":
        _shape(base, "bowl", "0.75 0 0.828 0 0 0", "cylinder", dict(radius=".105", length=".056"), ".88 .92 .95")
        _shape(base, "soup", "0.75 0 0.857 0 0 0", "cylinder", dict(radius=".092", length=".004"), ".89 .46 .09")
    elif activity == "desk":
        _shape(base, "keyboard", ".72 0 .817 0 0 0", "box", dict(size=".13 .39 .03"), ".11 .14 .16")
        for i in range(4):
            _shape(base, f"keys_{i}", f"{.68+i*.026} 0 .835 0 0 0", "box", dict(size=".019 .36 .007"), ".31 .34 .38")


def _tools(part):
    cigarette = part("cigarette")
    _shape(cigarette, "cigarette", ".048 0 0 0 1.5708 0", "cylinder", dict(radius=".005", length=".096"), ".97 .95 .88")
    _shape(cigarette, "filter", ".013 0 0 0 1.5708 0", "cylinder", dict(radius=".0053", length=".026"), ".69 .38 .16")
    _shape(cigarette, "ember", ".096 0 0 0 0 0", "sphere", dict(radius=".006"), "1 .22 .02")
    cloud = part("smoke")
    for i in range(4):
        _shape(
            cloud,
            "smoke" if i == 0 else f"wisp_{i}",
            f"{i*.018} 0 {i*.037} 0 0 0",
            "sphere",
            dict(radius=str(0.023 + 0.009 * i)),
            ".81 .84 .86",
            0.68 + 0.065 * i,
        )


def _mechanic(part, save, legs, head, torso):
    def fabric():
        return mesh._Mesh("plumber", 1536, 1024)

    cap, key, sleeve, forearm = (fabric() for _ in range(4))
    shin, thigh = fabric(), fabric()
    for sign in (-1, 1):
        plumber._boots_and_legs(legs, sign, shin, thigh)
    plumber._overalls(torso)
    plumber._cap(cap)
    plumber._sleeves(key, sleeve, forearm)
    plumber._wrench(key)
    grip = mesh._Portrait(mesh.PLUMBER)
    plumber.grip(grip)
    hand = mesh._Portrait(mesh.PLUMBER)
    mesh._hand(hand, -1, True)
    save(head, "cap", cap)
    save(part("shin"), "shin", shin)
    save(part("thigh"), "thigh", thigh)
    wrench = part("wrench")
    save(wrench, "wrench", key)
    save(wrench, "grip", grip)
    save(part("upper_r"), "upper_r", sleeve)
    save(part("lower_r"), "lower_r", forearm)
    save(part("hand_r"), "hand_r", hand)
    _tools(part)


def _seated_arm(f, sign, drop, part, save, activity):
    side = "l" if sign == 1 else "r"
    upper, lower = (mesh._Mesh("clothes", 1536, 1024) for _ in range(2))
    mesh._arm(upper, f.look, sign, drop, lower)
    hand = mesh._Portrait(f.portrait)
    mesh._hand(hand, sign, True)
    save(part("upper_" + side), "upper_" + side, upper)
    save(part("lower_" + side), "lower_" + side, lower)
    save(part("hand_" + side), "hand_" + side, hand)
    if activity == "eat" and sign == -1:
        spoon = part("spoon")
        _shape(spoon, "handle", ".075 0 0 0 1.5708 0", "cylinder", dict(radius=".006", length=".15"), ".64 .67 .72")
        _shape(spoon, "spoon", ".158 0 0 0 0 0", "cylinder", dict(radius=".024", length=".009"), ".76 .79 .83")


def add(world, plugin, folder, f):
    base = world.find(f"model[@name='{f.name}']")
    anchor = base.find("link")
    activity = activity_for(f)
    drop = round((people.REFERENCE_HEIGHT - people.SIT_TOP) * 1000) if f.sits else 0
    data = ET.SubElement(plugin, "resident", name=f.name, activity=activity)
    data.text = " ".join(map(str, (f.x, f.y, f.yaw, f.scale, drop / 1000, f.portrait)))

    def part(label):
        model = ET.SubElement(world, "model", name=f"{f.name}_{label}")
        ET.SubElement(model, "static").text = "true"
        ET.SubElement(model, "pose").text = base.findtext("pose")
        return ET.SubElement(model, "link", name="body")

    def save(link, label, obj):
        key = f"{f.name}_{label}_moving"
        obj.save(folder / f"{key}.obj")
        link.append(ET.fromstring(people._mesh(label, key, f.scale, 0)))

    head = part("head")
    face = anchor.find("visual[@name='head']")
    anchor.remove(face)
    head.append(face)
    hands = anchor.find("visual[@name='hands']")
    anchor.remove(hands)
    anchor.remove(anchor.find("visual[@name='clothes']"))
    body = part("torso")
    fabric = "plumber" if activity == "plumber" else "clothes"
    legs, torso = (mesh._Mesh(fabric, 1536, 1024) for _ in range(2))
    if activity == "plumber":
        _mechanic(part, save, legs, head, torso)
    else:
        mesh._torso(torso, f.look, drop)
        _props(anchor, activity)
        for sign in (-1, 1):
            mesh._leg(legs, f.look, sign, f.sits)
            if activity in ("desk", "eat"):
                _seated_arm(f, sign, drop, part, save, activity)
            else:
                mesh._arm(torso, f.look, sign, drop)
        if activity in ("stand", "sit"):
            body.append(hands)
    save(anchor, "legs", legs)
    save(body, "torso", torso)
