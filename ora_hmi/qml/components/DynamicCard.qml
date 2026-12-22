// DynamicCard.qml
import QtQuick
import QtQuick.Layouts

Item {
  id: root

  property var entries: []

  Rectangle {
    width: root.width
    height: root.height
    radius: 8
    color: "#192531"
    border.color: "#30404D"
    border.width: 1

    RowLayout {
      anchors.fill: parent

      Repeater {
        model: root.entries
      
        delegate: ColumnLayout {
          required property var modelData
          Layout.fillWidth: true
          Layout.preferredWidth: 0
          Layout.alignment: Qt.AlignTop

          Text {
            Layout.fillWidth: true
            Layout.topMargin: 6
            Layout.leftMargin: 8
            font.pixelSize: 12
            font.bold: true
            color: "white"
            text: modelData.title ?? "TITLE"
            font.capitalization: Font.AllUppercase
          }

          Text {
            Layout.fillWidth: true
            Layout.leftMargin: 16
            color: "white"
            text: modelData.text ?? "INFO"
          }
        }
      }
    }
  }
}
