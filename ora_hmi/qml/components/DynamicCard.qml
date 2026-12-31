// DynamicCard.qml
import QtQuick
import QtQuick.Layouts

import "../theme"

Item {
  id: root

  property var entries: []

  Rectangle {
    width: root.width
    height: root.height
    radius: 4
    color: Theme.surface
    border.color: Theme.border
    border.width: 1

    RowLayout {
      anchors.fill: parent

      Repeater {
        model: root.entries
      
        delegate: ColumnLayout {
          required property var modelData
          Layout.fillWidth: true
          Layout.fillHeight: true
          Layout.preferredWidth: 0
          Layout.alignment: Qt.AlignTop

          Rectangle {
            Layout.fillWidth: true
            implicitHeight: titleText.implicitHeight + 12
            radius: 4
            color: Theme.surfaceInset
            Layout.leftMargin: 4
            Layout.topMargin: 4
            Layout.rightMargin: 4

            Text {
              id: titleText

              anchors.left: parent.left
              anchors.leftMargin: 8
              anchors.verticalCenter: parent.verticalCenter
              font.pixelSize: 12
              color: Theme.textSecondary
              text: modelData.title ?? "TITLE"
            }
          }
          

          ColumnLayout {
            Layout.fillWidth: true
            Layout.fillHeight: true

            Text {
              id: dataText

              Layout.fillWidth: true
              verticalAlignment: Text.AlignTop
              horizontalAlignment: Text.AlignHCenter
              color: Theme.textPrimary
              text: modelData.text ?? "INFO"
            }
            Text {
              id: unitText

              Layout.fillWidth: true
              Layout.fillHeight: true
              verticalAlignment: Text.AlignTop
              horizontalAlignment: Text.AlignHCenter
              color: Theme.textMuted
              text: modelData.unit ?? ""
            }
          }
          
        }
      }
    }
  }
}
