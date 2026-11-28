#pragma once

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

// Qt
#include <QWidget>

class ccPointCloud;
class QSlider;
class QDoubleSpinBox;

//! X-ray exposure editor widget for properties list dialog
class xRayExposureWidget : public QWidget
{
	Q_OBJECT

  public:
	//! Default constructor
	explicit xRayExposureWidget(ccPointCloud* cloud, QWidget* parent = nullptr);

	//! Destructor
	~xRayExposureWidget() override = default;

	//! Returns the slider
	QSlider* slider() const
	{
		return m_slider;
	}

	//! Returns the spin box
	QDoubleSpinBox* spinBox() const
	{
		return m_spinBox;
	}

	//! Updates the widget with a given point cloud
	/** Only works if the point cloud is the same as the one passed to the constructor.
	 **/
	void updateWith(ccPointCloud* cloud);

  protected:
	ccPointCloud*   m_cloud;   //!< Associated point cloud
	QSlider*        m_slider;  //!< Slider to edit the exposure value
	QDoubleSpinBox* m_spinBox; //!< Spin box to edit the exposure value
};
