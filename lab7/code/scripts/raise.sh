#!/bin/bash
# Bring the window whose title contains $1 to the front (GNOME Shell 3.36 Eval)
export DBUS_SESSION_BUS_ADDRESS=unix:path=/run/user/1000/bus
gdbus call --session --dest org.gnome.Shell --object-path /org/gnome/Shell --method org.gnome.Shell.Eval "global.get_window_actors().map(a=>a.meta_window).filter(w=>w.title&&w.title.includes(\"$1\")).map(w=>{w.activate(global.get_current_time()); return w.title;}).join(\"|\")"
