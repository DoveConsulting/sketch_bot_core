/********************************************************************************
** Form generated from reading UI file 'formNfHyni.ui'
**
** Created by: Qt User Interface Compiler version 5.15.3
**
** WARNING! All changes made in this file will be lost when recompiling UI file!
********************************************************************************/

#ifndef FORMNFHYNI_H
#define FORMNFHYNI_H

#include <QtCore/QVariant>
#include <QtWidgets/QApplication>
#include <QtWidgets/QGridLayout>
#include <QtWidgets/QPushButton>
#include <QtWidgets/QWidget>

QT_BEGIN_NAMESPACE

class Ui_Form
{
public:
    QGridLayout *gridLayout;
    QPushButton *home_pushButton;
    QPushButton *import_gcode_pushButton;
    QPushButton *set_sketch_origin_pushButton;
    QPushButton *sketch_image_pushButton;

    void setupUi(QWidget *Form)
    {
        if (Form->objectName().isEmpty())
            Form->setObjectName(QString::fromUtf8("Form"));
        Form->resize(481, 505);
        gridLayout = new QGridLayout(Form);
        gridLayout->setObjectName(QString::fromUtf8("gridLayout"));
        home_pushButton = new QPushButton(Form);
        home_pushButton->setObjectName(QString::fromUtf8("home_pushButton"));
        QSizePolicy sizePolicy(QSizePolicy::Minimum, QSizePolicy::Preferred);
        sizePolicy.setHorizontalStretch(0);
        sizePolicy.setVerticalStretch(0);
        sizePolicy.setHeightForWidth(home_pushButton->sizePolicy().hasHeightForWidth());
        home_pushButton->setSizePolicy(sizePolicy);

        gridLayout->addWidget(home_pushButton, 3, 2, 1, 1);

        import_gcode_pushButton = new QPushButton(Form);
        import_gcode_pushButton->setObjectName(QString::fromUtf8("import_gcode_pushButton"));
        sizePolicy.setHeightForWidth(import_gcode_pushButton->sizePolicy().hasHeightForWidth());
        import_gcode_pushButton->setSizePolicy(sizePolicy);

        gridLayout->addWidget(import_gcode_pushButton, 1, 2, 1, 1);

        set_sketch_origin_pushButton = new QPushButton(Form);
        set_sketch_origin_pushButton->setObjectName(QString::fromUtf8("set_sketch_origin_pushButton"));
        sizePolicy.setHeightForWidth(set_sketch_origin_pushButton->sizePolicy().hasHeightForWidth());
        set_sketch_origin_pushButton->setSizePolicy(sizePolicy);

        gridLayout->addWidget(set_sketch_origin_pushButton, 2, 2, 1, 1);

        sketch_image_pushButton = new QPushButton(Form);
        sketch_image_pushButton->setObjectName(QString::fromUtf8("sketch_image_pushButton"));
        QSizePolicy sizePolicy1(QSizePolicy::Preferred, QSizePolicy::Preferred);
        sizePolicy1.setHorizontalStretch(0);
        sizePolicy1.setVerticalStretch(0);
        sizePolicy1.setHeightForWidth(sketch_image_pushButton->sizePolicy().hasHeightForWidth());
        sketch_image_pushButton->setSizePolicy(sizePolicy1);

        gridLayout->addWidget(sketch_image_pushButton, 4, 2, 1, 1);


        retranslateUi(Form);

        QMetaObject::connectSlotsByName(Form);
    } // setupUi

    void retranslateUi(QWidget *Form)
    {
        Form->setWindowTitle(QCoreApplication::translate("Form", "Form", nullptr));
        home_pushButton->setText(QCoreApplication::translate("Form", "Go Home", nullptr));
        import_gcode_pushButton->setText(QCoreApplication::translate("Form", "Import Gcode", nullptr));
        set_sketch_origin_pushButton->setText(QCoreApplication::translate("Form", "Set Sketch Origin", nullptr));
        sketch_image_pushButton->setText(QCoreApplication::translate("Form", "Sketch Image", nullptr));
    } // retranslateUi

};

namespace Ui {
    class Form: public Ui_Form {};
} // namespace Ui

QT_END_NAMESPACE

#endif // FORMNFHYNI_H
