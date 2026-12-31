// Header.qml
import QtQuick
import QtQuick.Layouts

import "../theme"

Item {
  id: root

  property var autonState: false

  Rectangle {
    anchors.top: parent.top
    anchors.left: parent.left
    anchors.topMargin: 10
    anchors.bottomMargin: 10

    Layout.fillWidth: true
    implicitHeight: 18 + 12 // Text Height + Margin
    color: Theme.background

    Text {
        id: titleText

        anchors.verticalCenter: parent.verticalCenter
        anchors.left: parent.left

        text: "Erdferkel Control Interface"
        color: Theme.textPrimary
        font.bold: true
        font.pointSize: 18
    }
  }

  Rectangle {
    anchors.top: parent.top
    anchors.right: parent.right
    anchors.topMargin: 10
    anchors.bottomMargin: 10

    Layout.fillWidth: true
    implicitWidth: 150
    implicitHeight: 16 + 12 // Text Height + Margin
    radius: 4
    color: Theme.surfaceRaised
    border.color: Theme.border
    border.width: 1

    Text {
        id: autonText

        anchors.verticalCenter: parent.verticalCenter
        anchors.horizontalCenter: parent.horizontalCenter
        anchors.rightMargin: 10

        text: autonState ? "AUTONOMOUS" : "MANUAL"
        color: autonState ? Theme.stateActive : Theme.stateManual
    }
  }
}
