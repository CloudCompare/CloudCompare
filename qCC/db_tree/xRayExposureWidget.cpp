// ##########################################################################
// #                                                                        #
// #                              CLOUDCOMPARE                              #
// #                                                                        #
// #  This program is free software; you can redistribute it and/or modify  #
// #  it under the terms of the GNU General Public License as published by  #
// #  the Free Software Foundation; version 2 or later of the License.      #
// #                                                                        #
// #  This program is distributed in the hope that it will be useful,       #
// #  but WITHOUT ANY WARRANTY; without even the implied warranty of        #
// #  MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the          #
// #  GNU General Public License for more details.                          #
// #                                                                        #
// #                    COPYRIGHT: CloudCompare project                     #
// #                                                                        #
// ##########################################################################

#include "xRayExposureWidget.h"

// qCC_db
#include <ccPointCloud.h>
#include <ccXRaySettings.h>

// Qt
#include <QHBoxLayout>
#include <QSlider>
#include <QSpinBox>
#include <QToolButton>

xRayExposureWidget::xRayExposureWidget(ccPointCloud* cloud, QWidget* parent /*=nullptr*/)
    : QWidget(parent)
    , m_cloud(cloud)
    , m_slider(new QSlider(Qt::Horizontal, this))
    , m_spinBox(new QDoubleSpinBox(this))
{
	auto* layout = new QHBoxLayout(this);
	layout->setContentsMargins(0, 0, 0, 0);

	// Add slider
	m_slider->setRange(-81, 80);
	layout->addWidget(m_slider, 1);
	// Add spin box
	m_spinBox->setRange(-8.1, 8.0);
	m_spinBox->setDecimals(1);
	m_spinBox->setSingleStep(0.1);
	m_spinBox->setSpecialValueText(tr("Default"));
	m_spinBox->setValue(m_spinBox->minimum());
	layout->addWidget(m_spinBox);

	// add reset button
	auto* resetButton = new QToolButton(this);
	resetButton->setIcon(QIcon(QStringLiteral(":/CC/images/smallReset.png")));
	resetButton->setToolTip(QObject::tr("Use default X-ray exposure"));
	layout->addWidget(resetButton);

	connect(resetButton, &QAbstractButton::clicked, this, [this]
	        {
		        m_spinBox->setValue(m_spinBox->minimum()); // force special value (= default)
	        });

	connect(m_slider, &QSlider::valueChanged, this, [this](int position)
	        {
			        double value = position / 10.0;
			        m_spinBox->setValue(value); });

	connect(m_spinBox, qOverload<double>(&QDoubleSpinBox::valueChanged), this, [this](double value)
	        {
					const QSignalBlocker blocker(m_slider);
					bool defaultExposure = false;
					if (value == -8.1) // special text/value
					{
						value = ccXRaySettings::Parameters().exposure;
						defaultExposure = true;
					}
					m_slider->setValue(static_cast<int>(value * 10.0));

					if (m_cloud)
					{
						m_cloud->setXRayExposureOverride(defaultExposure ? std::numeric_limits<double>::quiet_NaN() : value);
						m_cloud->redrawDisplay();
					} });
}

void xRayExposureWidget::updateWith(ccPointCloud* cloud)
{
	if (cloud != m_cloud || nullptr == cloud)
	{
		return;
	}

	const QSignalBlocker sliderBlocker(m_slider);

	double value = m_cloud->xRayExposureOverride();
	if (std::isnan(value))
	{
		m_spinBox->setValue(m_spinBox->minimum()); // display the special value text ("Default")
	}
	else
	{
		m_spinBox->setValue(value);
	}

	setEnabled(cloud->isXRayEnabled());
}
