// RViz panel for the isolated M2 preview. It only displays the plan tree and
// sends playback commands to the preview node; it has no controller access.
#include <QBrush>
#include <QColor>
#include <QHBoxLayout>
#include <QHeaderView>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>
#include <QLabel>
#include <QPushButton>
#include <QTimer>
#include <QTreeWidget>
#include <QTreeWidgetItem>
#include <QVBoxLayout>
#include <chrono>
#include <pluginlib/class_list_macros.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rviz_common/panel.hpp>
#include <std_msgs/msg/string.hpp>

namespace mtc_pick_place {

using Text = std_msgs::msg::String;

class PreviewPanel final : public rviz_common::Panel
{
  rclcpp::Node::SharedPtr node;
  rclcpp::executors::SingleThreadedExecutor executor;
  rclcpp::Subscription<Text>::SharedPtr tree_subscription;
  rclcpp::Subscription<Text>::SharedPtr status_subscription;
  rclcpp::Publisher<Text>::SharedPtr command_publisher;
  QTreeWidget* tree = new QTreeWidget;
  QLabel* state = new QLabel("等待 MTC 预览结果");
  QLabel* detail = new QLabel("规划结果只用于显示，不包含执行许可");
  QPushButton* play_all = new QPushButton("播放全部");
  QPushButton* play_stage = new QPushButton("播放所选阶段");
  QPushButton* stop = new QPushButton("停止");

  void send(const QJsonObject& command)
  {
    if (!command_publisher) return;
    Text message;
    message.data = QJsonDocument(command).toJson(QJsonDocument::Compact).toStdString();
    command_publisher->publish(message);
  }

  static QString status_text(const QString& status)
  {
    if (status == "planned") return "已规划";
    if (status == "failed") return "失败";
    if (status == "not_reached") return "未到达";
    return status;
  }

  static void color_status(QTreeWidgetItem* item, const QString& status)
  {
    if (status == "planned")
      item->setForeground(1, QBrush(QColor("#1f9d55")));
    else if (status == "failed")
      item->setForeground(1, QBrush(QColor("#c0392b")));
    else
      item->setForeground(1, QBrush(QColor("#7f8c8d")));
  }

  static void append_stage(QTreeWidgetItem* parent, const QJsonObject& stage)
  {
    auto* item = new QTreeWidgetItem(parent);
    const QString name = stage["name"].toString();
    const QString kind = stage["kind"].toString();
    const QString status = stage["status"].toString();
    item->setText(0, name);
    item->setText(1, status_text(status));
    item->setText(2, kind == "motion" ? QString::number(stage["samples"].toInt()) : QString("场景事件"));
    item->setData(0, Qt::UserRole, name);
    item->setData(0, Qt::UserRole + 1, kind);
    color_status(item, status);
    for (const auto& child : stage["children"].toArray()) append_stage(item, child.toObject());
  }

  void rebuild_tree(const QJsonObject& data)
  {
    tree->clear();
    for (const auto& group : data["stages"].toArray()) {
      const auto stage = group.toObject();
      auto* item = new QTreeWidgetItem(tree);
      item->setText(0, stage["name"].toString());
      item->setText(1, status_text(stage["status"].toString()));
      item->setText(2, "");
      item->setData(0, Qt::UserRole, stage["name"].toString());
      item->setData(0, Qt::UserRole + 1, "container");
      color_status(item, stage["status"].toString());
      for (const auto& child : stage["children"].toArray()) append_stage(item, child.toObject());
    }
    tree->expandAll();
    const QString plan = data["status"].toString();
    const QString failed = data["failed_stage"].toString();
    const QString reason = data["reason"].toString();
    QString text = plan == "planned" ? "规划完成，可预览分段轨迹" : "未找到完整方案";
    if (!failed.isEmpty()) text += " · 失败阶段 " + failed;
    state->setText(text);
    detail->setText(reason.isEmpty() ? "规划结果只用于显示，不包含执行许可" : reason);
    detail->setToolTip(reason);
  }

  void show_status(const QJsonObject& data)
  {
    const QString playback = data["state"].toString();
    const QString stage = data["stage"].toString();
    QString text;
    if (playback == "playing")
      text = "播放 " + stage + "  " + QString::number(data["sample"].toInt()) + "/" +
             QString::number(data["total"].toInt());
    else if (playback == "done")
      text = "播放完成";
    else if (playback == "stopped")
      text = "播放已停止";
    else if (playback == "error") {
      const QString plan = data["plan_status"].toString();
      text = plan == "no_solution" ? "没有可播放的完整方案" : "预览命令无效";
    } else if (playback == "ready")
      text = "预览已就绪";
    else
      text = playback;
    state->setText(text);
    const QString reason = data["reason"].toString();
    if (!reason.isEmpty()) {
      detail->setText(reason);
      detail->setToolTip(reason);
    }
  }

public:
  explicit PreviewPanel(QWidget* parent = nullptr) : rviz_common::Panel(parent)
  {
    auto* layout = new QVBoxLayout;
    tree->setColumnCount(3);
    tree->setHeaderLabels({ "阶段", "状态", "采样" });
    tree->header()->setSectionResizeMode(0, QHeaderView::Stretch);
    tree->header()->setSectionResizeMode(1, QHeaderView::ResizeToContents);
    tree->header()->setSectionResizeMode(2, QHeaderView::ResizeToContents);
    layout->addWidget(state);
    layout->addWidget(tree, 1);
    layout->addWidget(detail);
    auto* buttons = new QHBoxLayout;
    buttons->addWidget(play_all);
    buttons->addWidget(play_stage);
    buttons->addWidget(stop);
    layout->addLayout(buttons);
    setLayout(layout);

    connect(play_all, &QPushButton::clicked, this, [this] { send(QJsonObject{ { "action", "play_all" } }); });
    connect(stop, &QPushButton::clicked, this, [this] { send(QJsonObject{ { "action", "stop" } }); });
    connect(play_stage, &QPushButton::clicked, this, [this] {
      auto* item = tree->currentItem();
      if (!item) return;
      const QString stage = item->data(0, Qt::UserRole).toString();
      const QString kind = item->data(0, Qt::UserRole + 1).toString();
      if (stage.isEmpty() || kind != "motion") return;
      QJsonObject command;
      command["action"] = "play_stage";
      command["stage"] = stage;
      send(command);
    });
  }

  void onInitialize() override
  {
    node = std::make_shared<rclcpp::Node>("mtc_preview_panel", "/mtc_preview",
                                          rclcpp::NodeOptions().use_global_arguments(false));
    executor.add_node(node);
    const auto qos = rclcpp::QoS(1).reliable().transient_local();
    tree_subscription = node->create_subscription<Text>("task_tree", qos, [this](Text::ConstSharedPtr message) {
      rebuild_tree(QJsonDocument::fromJson(QByteArray::fromStdString(message->data)).object());
    });
    status_subscription = node->create_subscription<Text>("status", qos, [this](Text::ConstSharedPtr message) {
      show_status(QJsonDocument::fromJson(QByteArray::fromStdString(message->data)).object());
    });
    command_publisher = node->create_publisher<Text>("command", 10);
    auto* timer = new QTimer(this);
    connect(timer, &QTimer::timeout, this, [this] { executor.spin_some(std::chrono::milliseconds(10)); });
    timer->start(50);
  }
};

}  // namespace mtc_pick_place

PLUGINLIB_EXPORT_CLASS(mtc_pick_place::PreviewPanel, rviz_common::Panel)
