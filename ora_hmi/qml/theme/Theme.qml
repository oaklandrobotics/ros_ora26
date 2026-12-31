pragma Singleton

import QtQuick

QtObject {
    // Backgrounds
    readonly property color background: "#101821"
    readonly property color surface: "#18232F"
    readonly property color surfaceRaised: "#202E3C"
    readonly property color surfaceInset: "#0B121A"
    readonly property color border: "#344657"
    readonly property color borderActive: "#597187"

    // Text
    readonly property color textPrimary: "#F1F5F9"
    readonly property color textSecondary: "#B0C0CF"
    readonly property color textMuted: "#8295A8"
    readonly property color textDisabled: "#607284"
    readonly property color accentPrimary: "#38BDF8"
    readonly property color accentSecondary: "#818CF8"

    // Alarms
    readonly property color alarmCritical: "#FF5D73"
    readonly property color alarmHigh: "#FF9F43"
    readonly property color alarmMedium: "#FACC15"
    readonly property color alarmLow: "#C4B5FD"

    // Operational states
    readonly property color stateHealthy: "#4ADE80"
    readonly property color stateActive: "#22D3EE"
    readonly property color stateManual: "#93C5FD"
    readonly property color stateInitializing: "#CBD5E1"
    readonly property color stateInactive: "#94A3B8"
    readonly property color stateUnknown: "#64748B"
}