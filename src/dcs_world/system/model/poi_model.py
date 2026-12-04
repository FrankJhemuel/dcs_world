from dataclasses import dataclass, fields

@dataclass
class POIModel:
    """Represent the observations collected by a robot regarding points of interest."""

    timestamp: float
    id: str
    building_id: str
    
    
    @classmethod
    def from_status_message(cls, message: 'POIMessage') -> 'POIModel': #type: ignore
        """Create a POIModel from a POIMessage."""
        if message is None:
            raise ValueError("message cannot be None.")
        
        model_fields = {
            field.name
            for field in fields(cls)
        }

        values = {
            name: getattr(message, name)
            for name in model_fields
        }

        return cls(**values)