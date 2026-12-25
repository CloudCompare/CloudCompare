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
// #          COPYRIGHT: EDF R&D / TELECOM ParisTech (ENST-TSI)             #
// #                                                                        #
// ##########################################################################

#include "../include/AsciiFilter.h"

// Local
#include "../include/AsciiSaveDlg.h"

// CCCoreLib
#include <ScalarField.h>

// qCC_db
#include <cc2DLabel.h>
#include <ccCoordinateSystem.h>
#include <ccHObjectCaster.h>
#include <ccLog.h>
#include <ccPointCloud.h>
#include <ccProgressDialog.h>
#include <ccScalarField.h>

// Qt
#include <QFile>
#include <QFileInfo>
#include <QSharedPointer>
#include <QStringConverter>
#include <QTextStream>

// fast_float
#include <fast_float/fast_float.h>

// System
#include <algorithm>
#include <cassert>
#include <cfloat>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <new>
#include <string_view>
#include <vector>

// Semi-persistent parameters
static int  s_defaultSkippedLineCount = 0;
static int  s_outputCoordPrecision    = 8;
static int  s_outputSFPrecision       = 6;
static int  s_outputSeparatorIndex    = 0;
static bool s_saveSFBeforeColor       = false;
static bool s_saveColumnsNamesHeader  = false;
static bool s_savePointCountHeader    = false;
static bool s_doNotCreateLabels       = false;

//! Number of bytes inspected to guess the line ending style of a file
static constexpr qint64 LINE_ENDING_SNIFF_SIZE = 64 * 1024;

//! Returns whether some data uses legacy Mac line endings (a lone CR, without any LF)
static bool UsesLoneCRLineEndings(const char* data, qint64 size)
{
	bool crFound = false;
	for (qint64 i = 0; i < size; ++i)
	{
		if (data[i] == '\n')
		{
			// LF or CRLF: QTextStream already handles both
			return false;
		}
		if (data[i] == '\r')
		{
			crFound = true;
		}
	}

	return crFound;
}

namespace
{
	//! Read-only device that turns lone CR line endings into LF ones on the fly
	/** QTextStream::readLine only breaks on LF, so a file saved with legacy Mac
	    (CR only) line endings would be read as a single very long line. Such files
	    contain no LF at all, therefore replacing every CR by a LF is enough, and
	    leaves the rest of the content untouched.
	**/
	class CRToLFDevice : public QIODevice
	{
	  public:
		explicit CRToLFDevice(QIODevice& source)
		    : m_source(source)
		{
		}

		bool isSequential() const override
		{
			return m_source.isSequential();
		}

		qint64 size() const override
		{
			return m_source.size();
		}

		qint64 bytesAvailable() const override
		{
			return QIODevice::bytesAvailable() + m_source.bytesAvailable();
		}

		bool seek(qint64 pos) override
		{
			// one input byte always maps to exactly one output byte
			return QIODevice::seek(pos) && m_source.seek(pos);
		}

	  protected:
		qint64 readData(char* data, qint64 maxSize) override
		{
			qint64 bytesRead = m_source.read(data, maxSize);
			for (qint64 i = 0; i < bytesRead; ++i)
			{
				if (data[i] == '\r')
				{
					data[i] = '\n';
				}
			}

			return bytesRead;
		}

		qint64 writeData(const char*, qint64) override
		{
			return -1; // read-only
		}

	  private:
		QIODevice& m_source;
	};

	//! Returns whether a character is a white space for QString::simplified (ASCII characters only)
	inline bool IsAsciiSpace(char c)
	{
		return c == ' ' || (c >= '\t' && c <= '\r');
	}

	//! Returns whether some bytes are all ASCII characters
	bool IsAscii(const char* begin, const char* end)
	{
		// 8 bytes at a time
		for (; end - begin >= 8; begin += 8)
		{
			uint64_t word;
			std::memcpy(&word, begin, 8);
			if (word & 0x8080808080808080ULL)
			{
				return false;
			}
		}
		for (; begin != end; ++begin)
		{
			if (static_cast<unsigned char>(*begin) & 0x80)
			{
				return false;
			}
		}
		return true;
	}

	//! Converts a number the same way as QLocale::toDouble, but only for the usual formats
	/** Handles plain decimal numbers (optional '-' sign, digits, decimal point, exponent), possibly
	    surrounded by spaces. Anything else (thousands separators, '+' sign, inf, nan, out of range
	    values, etc.) returns false, and must go through QLocale::toDouble. Both conversions are
	    correctly rounded, so they give the very same values.
	**/
	bool ParseUsualNumber(std::string_view text, char decimalPoint, double& value)
	{
		// QLocale::toDouble ignores the leading and trailing white spaces
		const char* begin = text.data();
		const char* end   = begin + text.size();
		while (begin != end && *begin == ' ')
			++begin;
		while (end != begin && end[-1] == ' ')
			--end;

		// fast_float rejects the '+' sign, thousands separators, hexadecimal values, etc.
		const fast_float::parse_options options(fast_float::chars_format::general, decimalPoint);
		const auto                      result = fast_float::from_chars_advanced(begin, end, value, options);
		if (result.ec != std::errc() || result.ptr != end || !std::isfinite(value))
		{
			// invalid, inf, nan or overflow
			return false;
		}

		if (value == 0)
		{
			// underflow?
			for (const char* p = begin; p != end && *p != 'e' && *p != 'E'; ++p)
			{
				if (*p >= '1' && *p <= '9')
				{
					return false;
				}
			}
		}
		else if (std::fabs(value) < DBL_MIN)
		{
			// subnormal values are left to QLocale
			return false;
		}

		return true;
	}

	//! Converts an integer the same way as QString::toInt, but only for plain integers
	bool ParsePlainInteger(std::string_view text, int& value)
	{
		const char* p   = text.data();
		const char* end = p + text.size();
		bool        neg = (p != end && *p == '-');
		if (neg)
			++p;
		if (p == end || end - p > 9) // up to 9 digits: no overflow
		{
			return false;
		}
		int result = 0;
		for (; p != end; ++p)
		{
			if (*p < '0' || *p > '9')
			{
				return false;
			}
			result = result * 10 + (*p - '0');
		}
		value = neg ? -result : result;
		return true;
	}

	//! The parts of a line, converted the same way as with QString and QLocale
	/** The parts of pure ASCII lines are kept as bytes and the usual numbers are converted
	    much faster. The other parts and lines go through QString and QLocale, as before.
	**/
	class LineParts
	{
	  public:
		LineParts(const QLocale& locale, bool commaAsDecimal)
		    : m_locale(locale)
		    , m_decimalPoint(commaAsDecimal ? ',' : '.')
		{
		}

		//! Splits an ASCII line the same way as QString::simplified().split(separator)
		void splitAscii(const char* begin, const char* end, char separator)
		{
			m_useQString = false;
			m_asciiParts.clear();

			if (separator == ' ')
			{
				// the parts are simply the sequences of non white space characters
				const char* p = begin;
				while (true)
				{
					while (p != end && IsAsciiSpace(*p))
						++p;
					if (p == end)
						break;
					const char* partStart = p;
					while (p != end && !IsAsciiSpace(*p))
						++p;
					m_asciiParts.emplace_back(partStart, static_cast<size_t>(p - partStart));
				}
				if (m_asciiParts.empty())
				{
					// a blank line gives one empty part
					m_asciiParts.emplace_back(begin, 0);
				}
				return;
			}

			// simplify (no leading or trailing white space, and single spaces in between) and split at once
			m_buffer.resize(static_cast<size_t>(end - begin));
			char* const start        = m_buffer.data();
			char*       out          = start;
			const char* partStart    = start;
			bool        pendingSpace = false;
			for (const char* p = begin; p != end; ++p)
			{
				if (IsAsciiSpace(*p))
				{
					pendingSpace = (out != start);
					continue;
				}
				if (pendingSpace)
				{
					*out++       = ' ';
					pendingSpace = false;
				}
				if (*p == separator)
				{
					m_asciiParts.emplace_back(partStart, static_cast<size_t>(out - partStart));
					partStart = out + 1;
				}
				*out++ = *p;
			}
			m_asciiParts.emplace_back(partStart, static_cast<size_t>(out - partStart));
		}

		//! Splits a line with QString (as before)
		void split(const QString& line, char separator)
		{
			m_useQString   = true;
			m_qStringParts = line.simplified().split(separator);
		}

		int size() const
		{
			return m_useQString ? static_cast<int>(m_qStringParts.size()) : static_cast<int>(m_asciiParts.size());
		}

		QString text(int i) const
		{
			if (m_useQString)
			{
				return m_qStringParts[i];
			}
			return QString::fromLatin1(m_asciiParts[i].data(), static_cast<qsizetype>(m_asciiParts[i].size()));
		}

		//! Same as QLocale::toDouble
		double toDouble(int i, bool* ok = nullptr) const
		{
			double value = 0.0;
			if (!m_useQString && ParseUsualNumber(m_asciiParts[i], m_decimalPoint, value))
			{
				if (ok)
					*ok = true;
				return value;
			}
			return m_locale.toDouble(text(i), ok);
		}

		//! Same as QLocale::toFloat
		float toFloat(int i) const
		{
			double value = 0.0;
			if (!m_useQString && ParseUsualNumber(m_asciiParts[i], m_decimalPoint, value) && std::fabs(value) <= FLT_MAX)
			{
				return static_cast<float>(value);
			}
			return m_locale.toFloat(text(i));
		}

		//! Same as QString::toInt
		int toInt(int i) const
		{
			int value = 0;
			if (!m_useQString && ParsePlainInteger(m_asciiParts[i], value))
			{
				return value;
			}
			return text(i).toInt();
		}

	  private:
		const QLocale&                m_locale;
		const char                    m_decimalPoint;
		bool                          m_useQString = false;
		std::vector<char>             m_buffer;
		std::vector<std::string_view> m_asciiParts;
		QStringList                   m_qStringParts;
	};

	//! Reads the lines of a text stream the same way as QTextStream::readLine, but much faster
	/** The data is read as raw bytes: pure ASCII lines are used as is, the other ones are decoded
	    as UTF-8 (as QTextStream does). Data in another encoding (UTF-16 or UTF-32 byte order mark)
	    is still read with the QTextStream.
	**/
	class LineReader
	{
	  public:
		explicit LineReader(QTextStream& stream)
		    : m_stream(stream)
		{
			QIODevice* device = stream.device();
			if (device && stream.encoding() == QStringConverter::Utf8 && device->seek(0))
			{
				unsigned char bom[4] = {0, 0, 0, 0};
				const qint64  count  = device->peek(reinterpret_cast<char*>(bom), 4);
				const bool    utf16  = (count >= 2 && ((bom[0] == 0xFF && bom[1] == 0xFE) || (bom[0] == 0xFE && bom[1] == 0xFF)));
				const bool    utf32  = (count == 4 && bom[0] == 0 && bom[1] == 0 && bom[2] == 0xFE && bom[3] == 0xFF);
				if (!utf16 && !utf32)
				{
					m_device = device;
					if (count >= 3 && bom[0] == 0xEF && bom[1] == 0xBB && bom[2] == 0xBF)
					{
						// QTextStream skips the UTF-8 byte order mark
						char skipped[3];
						device->read(skipped, 3);
					}
				}
			}
			if (!m_device)
			{
				m_stream.seek(0);
			}
		}

		//! Reads the next line, returns false at the end of the data or if there is not enough memory (see outOfMemory)
		bool next()
		{
			if (m_outOfMemory)
			{
				return false;
			}

			try
			{
				if (!m_device)
				{
					m_line    = m_stream.readLine();
					m_isAscii = false;
					return !m_line.isNull();
				}

				size_t searchPos = m_pos; // where to look for the end of the line
				while (true)
				{
					const char* start = m_buffer.data() + m_pos;
					const char* end   = m_buffer.data() + m_end;
					const char* lf    = (searchPos != m_end ? static_cast<const char*>(std::memchr(m_buffer.data() + searchPos, '\n', m_end - searchPos)) : nullptr);
					if (lf || (m_atEnd && start != end))
					{
						const char* lineEnd = (lf ? lf : end);
						if (lineEnd != start && lineEnd[-1] == '\r')
						{
							// QTextStream drops the CR of a CRLF line ending (and a CR at the very end)
							--lineEnd;
						}
						m_lineBegin = start;
						m_lineEnd   = lineEnd;
						m_isAscii   = IsAscii(start, lineEnd);
						if (!m_isAscii)
						{
							m_line = QString::fromUtf8(start, static_cast<qsizetype>(lineEnd - start));
						}
						m_pos = (lf ? static_cast<size_t>(lf - m_buffer.data()) + 1 : m_end);
						return true;
					}
					if (m_atEnd)
					{
						return false;
					}
					// the incomplete line will be moved to the start of the buffer (no need to search it again)
					searchPos = m_end - m_pos;
					refill();
				}
			}
			catch (const std::bad_alloc&)
			{
				m_outOfMemory = true;
				return false;
			}
		}

		//! Whether the reading stopped because there was not enough memory
		bool outOfMemory() const
		{
			return m_outOfMemory;
		}

		bool isEmpty() const
		{
			return m_isAscii ? (m_lineBegin == m_lineEnd) : m_line.isEmpty();
		}

		bool isComment() const
		{
			return m_isAscii ? (m_lineEnd - m_lineBegin >= 2 && m_lineBegin[0] == '/' && m_lineBegin[1] == '/') : m_line.startsWith("//");
		}

		//! Number of characters (as in a QString)
		qint64 size() const
		{
			return m_isAscii ? static_cast<qint64>(m_lineEnd - m_lineBegin) : static_cast<qint64>(m_line.size());
		}

		//! Splits the current line, returns false if there is not enough memory
		bool split(char separator, LineParts& parts) const
		{
			try
			{
				if (m_isAscii)
				{
					parts.splitAscii(m_lineBegin, m_lineEnd, separator);
				}
				else
				{
					parts.split(m_line, separator);
				}
			}
			catch (const std::bad_alloc&)
			{
				return false;
			}
			return true;
		}

	  private:
		void refill()
		{
			// keep the incomplete line
			if (m_pos != 0)
			{
				const size_t remaining = m_end - m_pos;
				std::memmove(m_buffer.data(), m_buffer.data() + m_pos, remaining);
				m_pos = 0;
				m_end = remaining;
			}
			if (m_buffer.size() - m_end < c_blockSize)
			{
				// first block, or very long line
				m_buffer.resize(m_end + c_blockSize);
			}

			const qint64 bytesRead = m_device->read(m_buffer.data() + m_end, static_cast<qint64>(m_buffer.size() - m_end));
			if (bytesRead <= 0)
			{
				m_atEnd = true;
			}
			else
			{
				m_end += static_cast<size_t>(bytesRead);
			}
		}

		static constexpr size_t c_blockSize = 1 << 20;

		QTextStream&      m_stream;
		QIODevice*        m_device = nullptr;
		std::vector<char> m_buffer;
		size_t            m_pos         = 0;
		size_t            m_end         = 0;
		bool              m_atEnd       = false;
		bool              m_outOfMemory = false;

		// current line
		const char* m_lineBegin = nullptr;
		const char* m_lineEnd   = nullptr;
		bool        m_isAscii   = false;
		QString     m_line;
	};
} // namespace

void AsciiFilter::SetDefaultSkippedLineCount(int count)
{
	s_defaultSkippedLineCount = count;
}

void AsciiFilter::SetNoLabelCreated(bool state)
{
	s_doNotCreateLabels = state;
}

void AsciiFilter::SetOutputCoordsPrecision(int prec)
{
	s_outputCoordPrecision = prec;
}

void AsciiFilter::SetOutputSFPrecision(int prec)
{
	s_outputSFPrecision = prec;
}

void AsciiFilter::SetOutputSeparatorIndex(int separatorIndex)
{
	s_outputSeparatorIndex = separatorIndex;
}

void AsciiFilter::SaveSFBeforeColor(bool state)
{
	s_saveSFBeforeColor = state;
}

void AsciiFilter::SaveColumnsNamesHeader(bool state)
{
	s_saveColumnsNamesHeader = state;
}

void AsciiFilter::SavePointCountHeader(bool state)
{
	s_savePointCountHeader = state;
}

AsciiFilter::AsciiFilter()
    : FileIOFilter({"_ASCII Filter",
                    2.0f, // priority
                    QStringList{"txt", "asc", "neu", "xyz", "pts", "csv"},
                    "asc",
                    QStringList{GetFileFilter()},
                    QStringList{GetFileFilter()},
                    Import | Export | BuiltIn})
{
}

bool AsciiFilter::canSave(CC_CLASS_ENUM type, bool& multiple, bool& exclusive) const
{
	if (type == CC_TYPES::POINT_CLOUD          // only one cloud per file
	    || type == CC_TYPES::HIERARCHY_OBJECT) // but we can also save a group (each cloud inside will be saved as a separated file)
	{
		multiple  = true;
		exclusive = true;
		return true;
	}

	return false;
}

CC_FILE_ERROR AsciiFilter::saveToFile(ccHObject* entity, const QString& filename, const SaveParameters& parameters)
{
	assert(entity && !filename.isEmpty());

	AsciiSaveDlg saveDialog(parameters.parentWidget);

	saveDialog.setCoordsPrecision(s_outputCoordPrecision);
	saveDialog.setSfPrecision(s_outputSFPrecision);
	saveDialog.setSeparatorIndex(s_outputSeparatorIndex);
	saveDialog.enableSwapColorAndSF(s_saveSFBeforeColor);
	saveDialog.enableSaveColumnsNamesHeader(s_saveColumnsNamesHeader);
	saveDialog.enableSavePointCountHeader(s_savePointCountHeader);

	// if the dialog shouldn't be shown, we'll simply take the default values!
	static bool s_showDialog = true;
	if (parameters.alwaysDisplaySaveDialog && s_showDialog)
	{
		if (!saveDialog.exec())
		{
			return CC_FERR_CANCELED_BY_USER;
		}
		s_outputCoordPrecision   = saveDialog.coordsPrecision();
		s_outputSFPrecision      = saveDialog.sfPrecision();
		s_outputSeparatorIndex   = saveDialog.getSeparatorIndex();
		s_saveSFBeforeColor      = saveDialog.swapColorAndSF();
		s_saveColumnsNamesHeader = saveDialog.saveColumnsNamesHeader();
		s_savePointCountHeader   = saveDialog.savePointCountHeader();
	}

	if (!entity->isKindOf(CC_TYPES::POINT_CLOUD))
	{
		if (entity->isA(CC_TYPES::HIERARCHY_OBJECT)) // multiple clouds?
		{
			QFileInfo fi(filename);
			QString   extension = fi.suffix();
			QString   baseName  = fi.completeBaseName();
			QString   path      = fi.path();

			unsigned count = entity->getChildrenNumber();
			// we count the number of clouds first
			unsigned cloudCount = 0;
			{
				for (unsigned i = 0; i < count; ++i)
				{
					ccHObject* child = entity->getChild(i);
					if (child->isKindOf(CC_TYPES::POINT_CLOUD))
						++cloudCount;
				}
			}

			// we can now create the corresponding file(s)
			if (cloudCount > 1)
			{
				unsigned counter = 0;

				bool autoShow = s_showDialog;
				s_showDialog  = false;

				for (unsigned i = 0; i < count; ++i)
				{
					ccHObject* child = entity->getChild(i);
					if (child->isKindOf(CC_TYPES::POINT_CLOUD))
					{
						QString subFilename = path + QString("/");
						subFilename += QString(baseName).replace("cloudname", child->getName(), Qt::CaseInsensitive);
						counter++;
						assert(counter <= cloudCount);
						subFilename += QString("_%1").arg(cloudCount - counter, 6, 10, QChar('0'));
						if (!extension.isEmpty())
							subFilename += QString(".") + extension;

						CC_FILE_ERROR result = saveToFile(entity->getChild(i), subFilename, parameters);
						if (result != CC_FERR_NO_ERROR)
						{
							return result;
						}
						ccLog::Print(QString("[ASCII] Cloud '%1' has been saved in: %2").arg(child->getName(), subFilename));
					}
					else
					{
						ccLog::Warning(QString("[ASCII] Entity '%1' can't be saved this way!").arg(child->getName()));
					}
				}

				// restore previous state
				s_showDialog = autoShow;

				return CC_FERR_NO_ERROR;
			}
		}
		else
		{
			return CC_FERR_BAD_ARGUMENT;
		}
	}

	QFile file(filename);
	if (!file.open(QFile::WriteOnly | QFile::Truncate))
		return CC_FERR_WRITING;
	QTextStream stream(&file);

	ccGenericPointCloud* cloud = ccHObjectCaster::ToGenericPointCloud(entity);

	unsigned                           numberOfPoints = cloud->size();
	bool                               writeColors    = cloud->hasColors();
	bool                               writeNorms     = cloud->hasNormals();
	std::vector<ccScalarField::Shared> scalarFields;
	if (cloud->isKindOf(CC_TYPES::POINT_CLOUD))
	{
		ccPointCloud* ccCloud = static_cast<ccPointCloud*>(cloud);
		for (unsigned i = 0; i < ccCloud->getNumberOfScalarFields(); ++i)
		{
			scalarFields.push_back(ccCloud->getCCScalarField(i));
		}
	}
	bool writeSF = (!scalarFields.empty());

	// progress dialog
	std::unique_ptr<ccProgressDialog> pDlg;
	if (parameters.parentWidget)
	{
		pDlg = std::make_unique<ccProgressDialog>(true, parameters.parentWidget);
		pDlg->setMethodTitle(QObject::tr("Saving cloud [%1]").arg(cloud->getName()));
		pDlg->setInfo(QObject::tr("Number of points: %1").arg(numberOfPoints));
		pDlg->start();
	}
	CCCoreLib::NormalizedProgress nprogress(pDlg.get(), numberOfPoints);

	// non static parameters
	int   normalPrecision = 2 + sizeof(PointCoordinateType);
	QChar separator(saveDialog.getSeparator());
	bool  saveFloatColors  = saveDialog.saveFloatColors();
	bool  saveAlphaChannel = saveDialog.saveAlphaChannel();

	if (s_saveColumnsNamesHeader)
	{
		QString header("//");
		header.append(AsciiHeaderColumns::X());
		header.append(separator);
		header.append(AsciiHeaderColumns::Y());
		header.append(separator);
		header.append(AsciiHeaderColumns::Z());

		if (writeColors && !s_saveSFBeforeColor)
		{
			header.append(separator);
			header.append(saveFloatColors ? AsciiHeaderColumns::Rf() : AsciiHeaderColumns::R());
			header.append(separator);
			header.append(saveFloatColors ? AsciiHeaderColumns::Gf() : AsciiHeaderColumns::G());
			header.append(separator);
			header.append(saveFloatColors ? AsciiHeaderColumns::Bf() : AsciiHeaderColumns::B());
			if (saveAlphaChannel)
			{
				header.append(separator);
				header.append(saveFloatColors ? AsciiHeaderColumns::Af() : AsciiHeaderColumns::A());
			}
		}

		if (writeSF)
		{
			// add each associated SF name
			for (const auto& sf : scalarFields)
			{
				QString sfName(QString::fromStdString(sf->getName()));
				sfName.replace(separator, '_');
				header.append(separator);
				header.append(sfName);
			}
		}

		if (writeColors && s_saveSFBeforeColor)
		{
			header.append(separator);
			header.append(saveFloatColors ? AsciiHeaderColumns::Rf() : AsciiHeaderColumns::R());
			header.append(separator);
			header.append(saveFloatColors ? AsciiHeaderColumns::Gf() : AsciiHeaderColumns::G());
			header.append(separator);
			header.append(saveFloatColors ? AsciiHeaderColumns::Bf() : AsciiHeaderColumns::B());
			if (saveAlphaChannel)
			{
				header.append(separator);
				header.append(saveFloatColors ? AsciiHeaderColumns::Af() : AsciiHeaderColumns::A());
			}
		}

		if (writeNorms)
		{
			header.append(separator);
			header.append(AsciiHeaderColumns::Nx());
			header.append(separator);
			header.append(AsciiHeaderColumns::Ny());
			header.append(separator);
			header.append(AsciiHeaderColumns::Nz());
		}

		stream << header << "\n";
	}

	if (s_savePointCountHeader)
	{
		stream << QString::number(numberOfPoints) << "\n";
	}

	CC_FILE_ERROR result = CC_FERR_NO_ERROR;
	for (unsigned i = 0; i < numberOfPoints; ++i)
	{
		// line for the current point
		QString line;

		// write current point coordinates
		const CCVector3* P       = cloud->getPoint(i);
		CCVector3d       Pglobal = cloud->toGlobal3d<PointCoordinateType>(*P);
		line.append(QString::number(Pglobal.x, 'f', s_outputCoordPrecision));
		line.append(separator);
		line.append(QString::number(Pglobal.y, 'f', s_outputCoordPrecision));
		line.append(separator);
		line.append(QString::number(Pglobal.z, 'f', s_outputCoordPrecision));

		QString colorLine;
		if (writeColors)
		{
			// add rgb color
			const ccColor::Rgba& col = cloud->getPointColor(i);
			if (saveFloatColors)
			{
				colorLine.append(separator);
				colorLine.append(QString::number(static_cast<double>(col.r) / ccColor::MAX));
				colorLine.append(separator);
				colorLine.append(QString::number(static_cast<double>(col.g) / ccColor::MAX));
				colorLine.append(separator);
				colorLine.append(QString::number(static_cast<double>(col.b) / ccColor::MAX));
				if (saveAlphaChannel)
				{
					colorLine.append(separator);
					colorLine.append(QString::number(static_cast<double>(col.a) / ccColor::MAX));
				}
			}
			else
			{
				colorLine.append(separator);
				colorLine.append(QString::number(col.r));
				colorLine.append(separator);
				colorLine.append(QString::number(col.g));
				colorLine.append(separator);
				colorLine.append(QString::number(col.b));
				if (saveAlphaChannel)
				{
					colorLine.append(separator);
					colorLine.append(QString::number(col.a));
				}
			}

			if (!s_saveSFBeforeColor)
			{
				line.append(colorLine);
			}
		}

		if (writeSF)
		{
			// add each associated SF values
			for (const auto& sf : scalarFields)
			{
				line.append(separator);
				ScalarType sfVal = sf->getValue(i);
				line.append(QString::number(sfVal, 'f', s_outputSFPrecision));
			}
		}

		if (writeColors && s_saveSFBeforeColor)
			line.append(colorLine);

		if (writeNorms)
		{
			// add normal vector
			const CCVector3& N = cloud->getPointNormal(i);
			line.append(separator);
			line.append(QString::number(N.x, 'f', normalPrecision));
			line.append(separator);
			line.append(QString::number(N.y, 'f', normalPrecision));
			line.append(separator);
			line.append(QString::number(N.z, 'f', normalPrecision));
		}

		stream << line << "\n";

		if (pDlg && !nprogress.oneStep())
		{
			result = CC_FERR_CANCELED_BY_USER;
			break;
		}
	}

	return result;
}

CC_FILE_ERROR AsciiFilter::loadFile(const QString&  filename,
                                    ccHObject&      container,
                                    LoadParameters& parameters)
{
	QFile file(filename);
	if (!file.exists())
	{
		return CC_FERR_UNKNOWN_FILE;
	}
	if (!file.open(QFile::ReadOnly))
	{
		return CC_FERR_READING;
	}

	// files saved with legacy Mac line endings (a lone CR) would otherwise be read as a single line
	std::unique_ptr<CRToLFDevice> crToLFDevice;
	{
		const QByteArray head = file.peek(LINE_ENDING_SNIFF_SIZE); // doesn't move the read position
		if (UsesLoneCRLineEndings(head.constData(), head.size()))
		{
			ccLog::Warning(QString("[ASCII] File '%1' uses legacy Mac line endings (CR): they will be read as regular ones").arg(filename));
			crToLFDevice = std::make_unique<CRToLFDevice>(file);
			if (!crToLFDevice->open(QIODevice::ReadOnly))
			{
				return CC_FERR_READING;
			}
		}
	}

	QTextStream stream(crToLFDevice ? static_cast<QIODevice*>(crToLFDevice.get()) : static_cast<QIODevice*>(&file));

	return loadStream(stream, filename, file.size(), container, parameters);
}

CC_FILE_ERROR AsciiFilter::loadAsciiData(const QByteArray& data,
                                         QString           sourceName,
                                         ccHObject&        container,
                                         LoadParameters&   parameters)
{
	// same as above, but the data is already in memory so it can be converted directly
	QByteArray        convertedData;
	const QByteArray* inputData = &data;
	if (UsesLoneCRLineEndings(data.constData(), std::min<qint64>(data.size(), LINE_ENDING_SNIFF_SIZE)))
	{
		ccLog::Warning(QString("[ASCII] '%1' uses legacy Mac line endings (CR): they will be read as regular ones").arg(sourceName));
		convertedData = data;
		convertedData.replace('\r', '\n');
		inputData = &convertedData;
	}

	QTextStream stream(*inputData);

	return loadStream(stream, sourceName, data.size(), container, parameters);
}

CC_FILE_ERROR AsciiFilter::loadStream(QTextStream&    stream,
                                      QString         filenameOrTitle,
                                      qint64          dataSize,
                                      ccHObject&      container,
                                      LoadParameters& parameters)
{
	if (dataSize == 0)
	{
		return CC_FERR_NO_LOAD;
	}

	bool forceDialogDisplay = parameters.alwaysDisplayLoadDialog;

	AsciiOpenDlg openDialog(parameters.parentWidget);
	if (s_defaultSkippedLineCount > 0)
	{
		// lines to skip set from the command line (-SKIP option)
		openDialog.setSkippedLines(s_defaultSkippedLineCount);
	}
	if (openDialog.setInput(filenameOrTitle, &stream, parameters.alwaysDisplayLoadDialog))
	{
		// if we should use the previous sequence ('Apply all')
		forceDialogDisplay = parameters.sessionStart; // apply all cannot apply to a new session
	}

	QString dummyStr;
	if (forceDialogDisplay
	    || !AsciiOpenDlg::CheckOpenSequence(openDialog.getOpenSequence(), dummyStr))
	{
		// show the dialog
		if (!openDialog.exec())
		{
			// process was cancelled
			return CC_FERR_CANCELED_BY_USER;
		}
	}

	// we compute the approximate line number
	double   averageLineSize          = openDialog.getAverageLineSize();
	unsigned approximateNumberOfLines = static_cast<unsigned>(ceil(dataSize / averageLineSize));

	AsciiOpenDlg::Sequence openSequence    = openDialog.getOpenSequence();
	char                   separator       = static_cast<char>(openDialog.getSeparator());
	bool                   commaAsDecimal  = openDialog.useCommaAsDecimal();
	unsigned               maxCloudSize    = openDialog.getMaxCloudSize();
	unsigned               skipLineCount   = openDialog.getSkippedLinesCount();
	bool                   showLabelsIn2D  = openDialog.showLabelsIn2D();
	double                 quaternionScale = openDialog.getQuaternionScale();

	return loadCloudFromFormatedAsciiStream(stream,
	                                        filenameOrTitle,
	                                        container,
	                                        openSequence,
	                                        separator,
	                                        commaAsDecimal,
	                                        approximateNumberOfLines,
	                                        dataSize,
	                                        maxCloudSize,
	                                        skipLineCount,
	                                        quaternionScale,
	                                        parameters,
	                                        showLabelsIn2D);
}

struct cloudAttributesDescriptor
{
	ccPointCloud*         cloud;
	static const unsigned c_attribCount = 18;
	union
	{
		struct
		{
			int xCoordIndex;
			int yCoordIndex;
			int zCoordIndex;
			int xNormIndex;
			int yNormIndex;
			int zNormIndex;
			int redIndex;
			int greenIndex;
			int blueIndex;
			int alphaIndex;
			int iRgbaIndex;
			int fRgbaIndex;
			int greyIndex;
			int qwIndex;
			int qxIndex;
			int qyIndex;
			int qzIndex;
			int labelIndex;
		};
		int indexes[c_attribCount];
	};
	std::vector<int>                   scalarIndexes;
	std::vector<ccScalarField::Shared> scalarFields;
	bool                               hasNorms;
	bool                               hasRGBColors;
	bool                               hasFloatRGBColors[4];
	bool                               hasQuaternion;

	cloudAttributesDescriptor()
	{
		reset();
	}

	void reset()
	{
		cloud = nullptr;
		for (int& index : indexes)
		{
			index = -1;
		}
		hasNorms             = false;
		hasRGBColors         = false;
		hasFloatRGBColors[0] = hasFloatRGBColors[1] = hasFloatRGBColors[2] = hasFloatRGBColors[3] = false;
		hasQuaternion                                                                             = false;

		scalarIndexes.clear();
		scalarFields.clear();
	}

	void updateMaxIndex(int& maxIndex)
	{
		for (int attribIndex : indexes)
			maxIndex = std::max(attribIndex, maxIndex);

		for (int sfIndex : scalarIndexes)
			maxIndex = std::max(sfIndex, maxIndex);
	}
};

void clearStructure(cloudAttributesDescriptor& cloudDesc)
{
	delete cloudDesc.cloud;
	cloudDesc.cloud = nullptr;
	cloudDesc.reset();
}

cloudAttributesDescriptor prepareCloud(const AsciiOpenDlg::Sequence& openSequence,
                                       unsigned                      numberOfPoints,
                                       int&                          maxIndex,
                                       unsigned                      step = 1)
{
	ccPointCloud* cloud = new ccPointCloud();
	if (!cloud || !cloud->reserveThePointsTable(numberOfPoints))
	{
		delete cloud;
		return {};
	}

	if (step == 1)
		cloud->setName("unnamed - Cloud");
	else
		cloud->setName(QString("unnamed - Cloud (part %1)").arg(step));

	cloudAttributesDescriptor cloudDesc;
	cloudDesc.cloud = cloud;

	int           seqSize              = static_cast<int>(openSequence.size());
	unsigned char quaternionComponents = 0;
	for (int i = 0; i < seqSize; ++i)
	{
		switch (openSequence[i].type)
		{
		case ASCII_OPEN_DLG_None:
			break;
		case ASCII_OPEN_DLG_X:
			cloudDesc.xCoordIndex = i;
			break;
		case ASCII_OPEN_DLG_Y:
			cloudDesc.yCoordIndex = i;
			break;
		case ASCII_OPEN_DLG_Z:
			cloudDesc.zCoordIndex = i;
			break;
		case ASCII_OPEN_DLG_NX:
			if (cloud->reserveTheNormsTable())
			{
				cloudDesc.xNormIndex = i;
				cloudDesc.hasNorms   = true;
				cloud->showNormals(true);
			}
			else
			{
				ccLog::Warning("Failed to allocate memory for normals! (skipped)");
			}
			break;
		case ASCII_OPEN_DLG_NY:
			if (cloud->reserveTheNormsTable())
			{
				cloudDesc.yNormIndex = i;
				cloudDesc.hasNorms   = true;
				cloud->showNormals(true);
			}
			else
			{
				ccLog::Warning("Failed to allocate memory for normals! (skipped)");
			}
			break;
		case ASCII_OPEN_DLG_NZ:
			if (cloud->reserveTheNormsTable())
			{
				cloudDesc.zNormIndex = i;
				cloudDesc.hasNorms   = true;
				cloud->showNormals(true);
			}
			else
			{
				ccLog::Warning("Failed to allocate memory for normals! (skipped)");
			}
			break;
		case ASCII_OPEN_DLG_Scalar:
		{
			int     sfIndex = cloud->getNumberOfScalarFields() + 1;
			QString sfName  = openSequence[i].header;
			if (sfName.isEmpty())
			{
				sfName = "Scalar field";
				if (sfIndex > 1)
					sfName += QString(" #%1").arg(sfIndex);
				// if (isPositive)
				//	sfName += QString(" (positive)");
			}
			else
			{
				sfName.replace('_', ' ');
			}

			auto sf    = std::make_shared<ccScalarField>(sfName.toStdString());
			int  sfIdx = cloud->addScalarField(sf);
			if (sfIdx >= 0)
			{
				cloudDesc.scalarIndexes.push_back(i);
				cloudDesc.scalarFields.push_back(sf);
			}
			else
			{
				ccLog::Warningf("Failed to add scalar field #%i to cloud! (skipped)", sfIndex);
			}
		}
		break;
		case ASCII_OPEN_DLG_Rf:
			cloudDesc.hasFloatRGBColors[0] = true;
		case ASCII_OPEN_DLG_R:
			if (cloud->reserveTheRGBTable())
			{
				cloudDesc.redIndex     = i;
				cloudDesc.hasRGBColors = true;
				cloud->showColors(true);
			}
			else
			{
				ccLog::Warning("Failed to allocate memory for colors! (skipped)");
			}
			break;
		case ASCII_OPEN_DLG_Gf:
			cloudDesc.hasFloatRGBColors[1] = true;
		case ASCII_OPEN_DLG_G:
			if (cloud->reserveTheRGBTable())
			{
				cloudDesc.greenIndex   = i;
				cloudDesc.hasRGBColors = true;
				cloud->showColors(true);
			}
			else
			{
				ccLog::Warning("Failed to allocate memory for colors! (skipped)");
			}
			break;
		case ASCII_OPEN_DLG_Bf:
			cloudDesc.hasFloatRGBColors[2] = true;
		case ASCII_OPEN_DLG_B:
			if (cloud->reserveTheRGBTable())
			{
				cloudDesc.blueIndex    = i;
				cloudDesc.hasRGBColors = true;
				cloud->showColors(true);
			}
			else
			{
				ccLog::Warning("Failed to allocate memory for colors! (skipped)");
			}
			break;
		case ASCII_OPEN_DLG_Af:
			cloudDesc.hasFloatRGBColors[3] = true;
		case ASCII_OPEN_DLG_A:
			if (cloud->reserveTheRGBTable())
			{
				cloudDesc.alphaIndex   = i;
				cloudDesc.hasRGBColors = true;
				cloud->showColors(true);
			}
			else
			{
				ccLog::Warning("Failed to allocate memory for colors! (skipped)");
			}
			break;
		case ASCII_OPEN_DLG_RGB32i:
		case ASCII_OPEN_DLG_RGB32f:
			if (cloud->reserveTheRGBTable())
			{
				if (openSequence[i].type == ASCII_OPEN_DLG_RGB32i)
					cloudDesc.iRgbaIndex = i;
				else
					cloudDesc.fRgbaIndex = i;
				cloudDesc.hasRGBColors = true;
				cloud->showColors(true);
			}
			else
			{
				ccLog::Warning("Failed to allocate memory for colors! (skipped)");
			}
			break;
		case ASCII_OPEN_DLG_Grey:
			if (cloud->reserveTheRGBTable())
			{
				cloudDesc.greyIndex = i;
				cloud->showColors(true);
			}
			else
			{
				ccLog::Warning("Failed to allocate memory for colors! (skipped)");
			}
			break;
		case ASCII_OPEN_DLG_QuatW:
			cloudDesc.qwIndex       = i;
			cloudDesc.hasQuaternion = (++quaternionComponents == 4);
			break;
		case ASCII_OPEN_DLG_QuatX:
			cloudDesc.qxIndex       = i;
			cloudDesc.hasQuaternion = (++quaternionComponents == 4);
			break;
		case ASCII_OPEN_DLG_QuatY:
			cloudDesc.qyIndex       = i;
			cloudDesc.hasQuaternion = (++quaternionComponents == 4);
			break;
		case ASCII_OPEN_DLG_QuatZ:
			cloudDesc.qzIndex       = i;
			cloudDesc.hasQuaternion = (++quaternionComponents == 4);
			break;
		case ASCII_OPEN_DLG_Label:
			assert(cloudDesc.labelIndex < 0); // There Can Be Only One
			cloudDesc.labelIndex = i;
			break;
		default:
			// unhandled case?
			assert(false);
			break;
		}
	}

	// we compute the max index for each cloud descriptor
	maxIndex = -1;
	cloudDesc.updateMaxIndex(maxIndex);

	return cloudDesc;
}

CC_FILE_ERROR AsciiFilter::loadCloudFromFormatedAsciiStream(QTextStream&                  stream,
                                                            QString                       filenameOrTitle,
                                                            ccHObject&                    container,
                                                            const AsciiOpenDlg::Sequence& openSequence,
                                                            char                          separator,
                                                            bool                          commaAsDecimal,
                                                            unsigned                      approximateNumberOfLines,
                                                            qint64                        fileSize,
                                                            unsigned                      maxCloudSize,
                                                            unsigned                      skipLines,
                                                            double                        quaternionScale,
                                                            LoadParameters&               parameters,
                                                            bool                          showLabelsIn2D /*=false*/)
{
	// we may have to "slice" clouds when opening them if they are too big!
	maxCloudSize            = std::min(maxCloudSize, CC_MAX_NUMBER_OF_POINTS_PER_CLOUD);
	unsigned cloudChunkSize = std::min(maxCloudSize, approximateNumberOfLines);
	unsigned cloudChunkPos  = 0;
	unsigned chunkRank      = 1;

	// we initialize the loading accelerator structure and point cloud
	int                       maxPartIndex = -1;
	cloudAttributesDescriptor cloudDesc    = prepareCloud(openSequence, cloudChunkSize, maxPartIndex, chunkRank);

	if (!cloudDesc.cloud)
	{
		return CC_FERR_NOT_ENOUGH_MEMORY;
	}

	// reads the data from the start
	LineReader reader(stream);
	qint64     charactersRead = 0;

	// we skip lines as defined on input
	{
		for (unsigned i = 0; i < skipLines;)
		{
			if (!reader.next())
			{
				// end of file (or not enough memory: reported below)
				break;
			}
			if (reader.isEmpty())
			{
				// empty lines are ignored
				continue;
			}
			charactersRead += reader.size();
			++i;
		}
	}

	// progress indicator
	std::unique_ptr<ccProgressDialog> pDlg(nullptr);
	if (parameters.parentWidget)
	{
		pDlg = std::make_unique<ccProgressDialog>(true, parameters.parentWidget);
		pDlg->setMethodTitle(QObject::tr("Open ASCII data [%1]").arg(filenameOrTitle));
		pDlg->setInfo(QObject::tr("Approximate number of points: %1").arg(approximateNumberOfLines));
		pDlg->start();
	}
	CCCoreLib::NormalizedProgress nprogress(pDlg.get(), approximateNumberOfLines);

	// buffers
	CCVector3d    P(0, 0, 0);
	CCVector3d    Pshift(0, 0, 0);
	CCVector3     N(0, 0, 0);
	ccColor::Rgba col(0, 0, 0, 255);
	bool          preserveCoordinateShift = true;

	// other useful variables
	unsigned linesRead  = 0;
	unsigned pointsRead = 0;

	CC_FILE_ERROR result = CC_FERR_NO_ERROR;

	QLocale   locale(commaAsDecimal ? QLocale::French : QLocale::English);
	LineParts parts(locale, commaAsDecimal);

	// main process
	unsigned nextLimit = /*cloudChunkPos+*/ cloudChunkSize;
	while (true)
	{
		// read next line
		if (!reader.next())
		{
			if (reader.outOfMemory())
			{
				ccLog::Error("Not enough memory! Process stopped ...");
				result = CC_FERR_NOT_ENOUGH_MEMORY;
			}
			// else end of file
			break;
		}
		charactersRead += reader.size();
		++linesRead;

		if (reader.isEmpty() || reader.isComment())
		{
			// empty lines and comments are ignored
			continue;
		}

		// if we have reached the max. number of points per cloud
		if (pointsRead == nextLimit)
		{
			ccLog::PrintDebugf("[ASCII] Point %i -> end of chunk (%i points)", pointsRead, cloudChunkSize);

			// we re-evaluate the average line size
			{
				double averageLineSize           = static_cast<double>(charactersRead) / (pointsRead + skipLines);
				double newNbOfLinesApproximation = std::max(1.0, static_cast<double>(fileSize) / averageLineSize - static_cast<double>(skipLines));

				// if approximation is smaller than actual one, we add 2% by default
				if (newNbOfLinesApproximation <= pointsRead)
				{
					newNbOfLinesApproximation = std::max(static_cast<double>(cloudChunkPos + cloudChunkSize) + 1.0, static_cast<double>(pointsRead) * 1.02);
				}
				approximateNumberOfLines = static_cast<unsigned>(ceil(newNbOfLinesApproximation));
				ccLog::PrintDebugf("[ASCII] New approximate nb of lines: %i", approximateNumberOfLines);
			}

			// we try to resize actual clouds
			if (cloudChunkSize < maxCloudSize || approximateNumberOfLines - cloudChunkPos <= maxCloudSize)
			{
				ccLog::PrintDebug("[ASCII] We choose to enlarge existing clouds");

				cloudChunkSize = std::min(maxCloudSize, approximateNumberOfLines - cloudChunkPos);
				if (!cloudDesc.cloud->reserve(cloudChunkSize))
				{
					ccLog::Error("Not enough memory! Process stopped ...");
					result = CC_FERR_NOT_ENOUGH_MEMORY;
					break;
				}
			}
			else // otherwise we have to create new clouds
			{
				ccLog::PrintDebug("[ASCII] We choose to instantiate new clouds");

				// we store (and resize) actual cloud
				if (!cloudDesc.cloud->resize(cloudChunkSize))
					ccLog::Warning("Memory reallocation failed ... some memory may have been wasted ...");
				if (!cloudDesc.scalarFields.empty())
				{
					for (const auto& scalarField : cloudDesc.scalarFields)
					{
						scalarField->computeMinAndMax();
					}
					cloudDesc.cloud->setCurrentDisplayedScalarField(0);
					cloudDesc.cloud->showSF(true);
				}
				// we add this cloud to the output container
				container.addChild(cloudDesc.cloud);
				cloudDesc.reset();

				// and create new one
				cloudChunkPos  = pointsRead;
				cloudChunkSize = std::min(maxCloudSize, approximateNumberOfLines - cloudChunkPos);
				cloudDesc      = prepareCloud(openSequence, cloudChunkSize, maxPartIndex, ++chunkRank);
				if (!cloudDesc.cloud)
				{
					ccLog::Error("Not enough memory! Process stopped ...");
					break;
				}
				if (preserveCoordinateShift)
				{
					cloudDesc.cloud->setGlobalShift(Pshift);
				}
			}

			// we update the progress info
			if (pDlg)
			{
				nprogress.scale(approximateNumberOfLines, 100, true);
				pDlg->setInfo(QObject::tr("Approximate number of points: %1").arg(approximateNumberOfLines));
			}

			nextLimit = cloudChunkPos + cloudChunkSize;
		}

		// we split current line
		if (!reader.split(separator, parts))
		{
			ccLog::Error("Not enough memory! Process stopped ...");
			result = CC_FERR_NOT_ENOUGH_MEMORY;
			break;
		}

		int nParts = parts.size();
		if (nParts > maxPartIndex) // fake loop for easy break
		{
			// read the point coordinates
			bool lineIsCorrupted = true;
			for (int step = 0; step < 1; ++step) // fake loop for easy break
			{
				bool ok = true;
				if (cloudDesc.xCoordIndex >= 0)
				{
					P.x = parts.toDouble(cloudDesc.xCoordIndex, &ok);
					if (!ok)
					{
						break;
					}
				}
				if (cloudDesc.yCoordIndex >= 0)
				{
					P.y = parts.toDouble(cloudDesc.yCoordIndex, &ok);
					if (!ok)
					{
						break;
					}
				}
				if (cloudDesc.zCoordIndex >= 0)
				{
					P.z = parts.toDouble(cloudDesc.zCoordIndex, &ok);
					if (!ok)
					{
						break;
					}
				}

				lineIsCorrupted = false;
			}

			if (lineIsCorrupted)
			{
				ccLog::Warningf("[AsciiFilter::Load] Line %i is corrupted (non numerical value found)", linesRead);
				continue;
			}

			// first point: check for 'big' coordinates
			if (pointsRead == 0)
			{
				if (HandleGlobalShift(P, Pshift, preserveCoordinateShift, parameters))
				{
					if (preserveCoordinateShift)
					{
						cloudDesc.cloud->setGlobalShift(Pshift);
					}
					ccLog::Warningf("[ASCIIFilter::loadFile] Cloud has been recentered! Translation: (%.2f ; %.2f ; %.2f)", Pshift.x, Pshift.y, Pshift.z);
				}
			}

			// add point
			cloudDesc.cloud->addPoint((P + Pshift).toPC());

			// Normal vector
			if (cloudDesc.hasNorms)
			{
				if (cloudDesc.xNormIndex >= 0)
					N.x = static_cast<PointCoordinateType>(parts.toDouble(cloudDesc.xNormIndex));
				if (cloudDesc.yNormIndex >= 0)
					N.y = static_cast<PointCoordinateType>(parts.toDouble(cloudDesc.yNormIndex));
				if (cloudDesc.zNormIndex >= 0)
					N.z = static_cast<PointCoordinateType>(parts.toDouble(cloudDesc.zNormIndex));
				cloudDesc.cloud->addNorm(N);
			}

			// Colors
			if (cloudDesc.hasRGBColors)
			{
				if (cloudDesc.iRgbaIndex >= 0)
				{
					const uint32_t rgba = parts.toInt(cloudDesc.iRgbaIndex);
					col.a               = ((rgba >> 24) & 0x0000ff);
					col.r               = ((rgba >> 16) & 0x0000ff);
					col.g               = ((rgba >> 8) & 0x0000ff);
					col.b               = ((rgba) & 0x0000ff);
				}
				else if (cloudDesc.fRgbaIndex >= 0)
				{
					const float    rgbaf = parts.toFloat(cloudDesc.fRgbaIndex);
					const uint32_t rgba  = *(reinterpret_cast<const uint32_t*>(&rgbaf));
					col.a                = ((rgba >> 24) & 0x0000ff);
					col.r                = ((rgba >> 16) & 0x0000ff);
					col.g                = ((rgba >> 8) & 0x0000ff);
					col.b                = ((rgba) & 0x0000ff);
				}
				else
				{
					if (cloudDesc.redIndex >= 0)
					{
						float multiplier = cloudDesc.hasFloatRGBColors[0] ? static_cast<float>(ccColor::MAX) : 1.0f;
						col.r            = static_cast<ColorCompType>(parts.toFloat(cloudDesc.redIndex) * multiplier);
					}
					if (cloudDesc.greenIndex >= 0)
					{
						float multiplier = cloudDesc.hasFloatRGBColors[1] ? static_cast<float>(ccColor::MAX) : 1.0f;
						col.g            = static_cast<ColorCompType>(parts.toFloat(cloudDesc.greenIndex) * multiplier);
					}
					if (cloudDesc.blueIndex >= 0)
					{
						float multiplier = cloudDesc.hasFloatRGBColors[2] ? static_cast<float>(ccColor::MAX) : 1.0f;
						col.b            = static_cast<ColorCompType>(parts.toFloat(cloudDesc.blueIndex) * multiplier);
					}
					if (cloudDesc.alphaIndex >= 0)
					{
						float multiplier = cloudDesc.hasFloatRGBColors[3] ? static_cast<float>(ccColor::MAX) : 1.0f;
						col.a            = static_cast<ColorCompType>(parts.toFloat(cloudDesc.alphaIndex) * multiplier);
					}
				}
				cloudDesc.cloud->addColor(col);
			}
			else if (cloudDesc.greyIndex >= 0)
			{
				col.r = col.g = col.b = static_cast<ColorCompType>(parts.toInt(cloudDesc.greyIndex));
				col.a                 = ccColor::MAX;
				cloudDesc.cloud->addColor(col);
			}

			// Scalar distance
			if (!cloudDesc.scalarIndexes.empty())
			{
				for (size_t j = 0; j < cloudDesc.scalarIndexes.size(); ++j)
				{
					ScalarType sfValue = static_cast<ScalarType>(parts.toDouble(cloudDesc.scalarIndexes[j]));
					cloudDesc.scalarFields[j]->addElement(sfValue);
				}
			}

			// Quaternion
			if (cloudDesc.hasQuaternion)
			{
				double quat[4]{parts.toDouble(cloudDesc.qwIndex),
				               parts.toDouble(cloudDesc.qxIndex),
				               parts.toDouble(cloudDesc.qyIndex),
				               parts.toDouble(cloudDesc.qzIndex)};

				ccGLMatrix mat = ccGLMatrix::FromQuaternion(quat);
				mat.setTranslation((P + Pshift).u);

				ccCoordinateSystem* cs = new ccCoordinateSystem(ccCoordinateSystem::DEFAULT_DISPLAY_SCALE,
				                                                CCCoreLib::PC_ONE,
				                                                &mat,
				                                                QString("Quaternion #%1").arg(cloudDesc.cloud->size()));
				cs->setVisible(true);
				cs->showAxisPlanes(false);
				cs->showAxisLines(true);
				cs->setDisplayScale(static_cast<PointCoordinateType>(quaternionScale));
				cloudDesc.cloud->addChild(cs);
			}

			// Label
			if (cloudDesc.labelIndex >= 0 && !s_doNotCreateLabels)
			{
				cc2DLabel* label = new cc2DLabel();
				label->addPickedPoint(cloudDesc.cloud, cloudDesc.cloud->size() - 1);
				label->setName(parts.text(cloudDesc.labelIndex));
				label->setDisplayedIn2D(showLabelsIn2D);
				label->displayPointLegend(!showLabelsIn2D);
				label->setVisible(true);
				cloudDesc.cloud->addChild(label);
			}

			++pointsRead;
		}
		else
		{
			ccLog::Warningf("[AsciiFilter::Load] Line %i is corrupted (found %i part(s) on %i expected)!", linesRead, nParts, maxPartIndex + 1);
		}

		if (pDlg && !nprogress.oneStep())
		{
			// cancel requested
			result = CC_FERR_CANCELED_BY_USER;
			break;
		}
	}

	if (cloudDesc.cloud)
	{
		if (cloudDesc.cloud->size() < cloudDesc.cloud->capacity())
		{
			cloudDesc.cloud->resize(cloudDesc.cloud->size());
		}

		// add cloud to output
		if (!cloudDesc.scalarFields.empty())
		{
			for (size_t j = 0; j < cloudDesc.scalarFields.size(); ++j)
			{
				if (cloudDesc.scalarFields[j]->resizeSafe(cloudDesc.cloud->size(), true, CCCoreLib::NAN_VALUE))
				{
					cloudDesc.scalarFields[j]->computeMinAndMax();
				}
				else
				{
					// nothing will happen, we just use too much memory...
				}
			}
			cloudDesc.cloud->setCurrentDisplayedScalarField(0);
			cloudDesc.cloud->showSF(true);
		}

		// position the labels
		if (cloudDesc.labelIndex >= 0 && !s_doNotCreateLabels)
		{
			ccHObject::Container labels;
			cloudDesc.cloud->filterChildren(labels, false, CC_TYPES::LABEL_2D, true);

			if (labels.size() > 1)
			{
				double angle_rad = (M_PI * 2) / labels.size();
				for (size_t i = 0; i < labels.size(); ++i)
				{
					// position the labels on a circle
					static_cast<cc2DLabel*>(labels[i])->setPosition(0.5 + 0.4 * cos(i * angle_rad), 0.5 + 0.4 * sin(i * angle_rad));
				}
			}
		}

		container.addChild(cloudDesc.cloud);
	}

	return result;
}
