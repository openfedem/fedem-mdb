// SPDX-FileCopyrightText: 2023 SAP SE
//
// SPDX-License-Identifier: Apache-2.0
//
// This file is part of FEDEM - https://openfedem.org
////////////////////////////////////////////////////////////////////////////////

/*!
  \file FmIsPositionedBase.H
  \brief Base class for positioned model data objects.
*/

#ifndef FM_IS_POSITIONED_BASE_H
#define FM_IS_POSITIONED_BASE_H

#include "vpmDB/FmIsPlottedBase.H"
#include "FFaLib/FFaContainers/FFaReference.H"
#include "FFaLib/FFaAlgebra/FFa3DLocation.H"
#include "FFaLib/FFaAlgebra/FFaMat34.H"
#include "FFaLib/FFaAlgebra/FFaMat33.H"

class FmSticker;
class FmAssemblyBase;


/*!
  \brief Base class for positioned model data objects.
  \details This class has additional data fields and associated methods
  for the positioning of the objects in 3D space.
  \author Jens Lien
*/

class FmIsPositionedBase : public FmIsPlottedBase
{
  //! \cond DO_NOT_DOCUMENT
  Fmd_DB_HEADER_INIT();
  //! \endcond

  using Stickers = std::vector<FmSticker*>; //!< Convenience type alias

public:
  //! \brief Returns the local coordinate system of this object.
  virtual const FaMat34& getLocalCS() const { return myCS.getValue(); }
  //! \brief Sets the local coordinate system for this object.
  virtual void setLocalCS(const FaMat34& localMat);

  //! \brief Returns the global coordinate system of this object.
  virtual FaMat34 getGlobalCS() const;
  //! \brief Sets the global coordinate system for this object.
  virtual void    setGlobalCS(const FaMat34& globalMat, bool = false);

  //! \brief Returns the local position of this object.
  virtual FaVec3  getTranslation() const;
  //! \brief Sets the local position for this object.
  virtual void    setTranslation(const FaVec3& translation);

  //! \brief Returns the local orientation of this object.
  virtual FaMat33 getOrientation() const;
  //! \brief Sets the local orientation for this object.
  virtual void    setOrientation(const FaMat33& orient, bool notify = false);

  //! \brief Gets all stickers connected to this object or its children.
  virtual void getStickers(Stickers& stck) const { this->getMyStickers(stck); }

  //! \brief Adds a sticker at the specified location connected to this object.
  void addSticker(const FaVec3& pos);
  //! \brief Returns \a true if this object has stickers associated with it.
  bool hasStickers() const;
  //! \brief Returns the number of stickers directly connected to this object.
  int  getNumberOfStickers() const;

  // From FmIsRenderedBase
  void updateChildrenDisplayTopology() override;

  //! \brief Returns a string used to identify this objects in GUI menus.
  virtual std::string getLinkIDString(bool objPrefix = false) const;

  //! \brief Returns \e true if this object can be translated.
  virtual bool isTranslatable() const { return false; }
  //! \brief Returns \e true if this object can be rotated.
  virtual char isRotatable() const { return false; }

  //! \brief Returns the parent assembly of this object (if positioned).
  FmAssemblyBase* getPositionedAssembly() const;

  //! \brief Assigns the #myPosRef field and updates #myLocation accordingly.
  bool setPosRef(FmIsPositionedBase* ref);
  //! \brief Returns the #myPosRef pointer.
  FmIsPositionedBase* getPosRef() const { return myPosRef.getPointer(); }

  //! \brief Assigns the #myRotRef field and updates #myLocation accordingly.
  bool setRotRef(FmIsPositionedBase* ref);
  //! \brief Returns the #myRotRef pointer.
  FmIsPositionedBase* getRotRef() const { return myRotRef.getPointer(); }

  //! \brief Assigns the #myLocation field and updates the others accordingly.
  void setLocation(const FFa3DLocation& loc);
  //! \brief Returns a const reference to the #myLocation value.
  const FFa3DLocation& getLocation() const { return myLocation.getValue(); }

  //! \brief Updates the #myLocation value.
  virtual void updateLocation(bool updateReferringObjs = true);

protected:
  //! \brief Default constructor
  FmIsPositionedBase(bool noFields = false);
  //! \brief The destructor deletes the connected loads and stickers, if any.
  virtual ~FmIsPositionedBase();

  //! \brief Gets all stickers directly connected to this object.
  void getMyStickers(Stickers& stickers) const;

  // From FmBase
  bool cloneLocal(FmBase* obj, int depth) override;

  //! Points to another positioned object used for the position reference
  FFaReference<FmIsPositionedBase> myPosRef;
  //! Database field for #myPosRef
  FFaField<FFaReferenceBase*>      myPosRefField;

  //! Points to another positioned object used for the orientation  reference
  FFaReference<FmIsPositionedBase> myRotRef;
  //! Database field for #myRotRef
  FFaField<FFaReferenceBase*>      myRotRefField;

  //! Additional data representing the position and orientation of this object
  FFaField<FFa3DLocation> myLocation;

  //! Local coordinate system of this object.
  //! Relative to its parent assembly or the part it is connected to.
  FFaField<FaMat34> myCS;

private:
  bool IAmSettingLocation; //!< Helper variable for manipulating the #myLocation
};

#endif
